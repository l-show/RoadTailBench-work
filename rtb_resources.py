"""Read-only GPU discovery and cooperative leases for local CARLA evaluations."""
import csv
import fcntl
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import tempfile


def discover_gpus():
    try:
        result = subprocess.run([
            'nvidia-smi', '--query-gpu=index,uuid,pci.bus_id,name,memory.total,memory.used,memory.free',
            '--format=csv,noheader,nounits'], capture_output=True, text=True, check=True, timeout=20)
    except (OSError, subprocess.SubprocessError) as exc:
        raise RuntimeError('Cannot discover NVIDIA GPUs with nvidia-smi: ' + str(exc))
    devices = []
    for row in csv.reader(result.stdout.splitlines()):
        if len(row) != 7:
            raise RuntimeError('Unexpected nvidia-smi GPU record')
        index, uuid, pci, name, total, used, free = [x.strip() for x in row]
        devices.append(dict(index=int(index), uuid=uuid, pci_bus_id=pci, name=name,
                            total_mib=int(total), used_mib=int(used), free_mib=int(free)))
    if not devices:
        raise RuntimeError('No NVIDIA GPU available')
    return devices


def resolve_gpu(selector, devices):
    value = str(selector)
    matches = [d for d in devices if value == str(d['index']) or value == d['uuid']]
    if len(matches) != 1:
        raise ValueError('Unknown GPU %s; select an index or full UUID from rtb.py gpus' % value)
    return dict(matches[0])


def vulkan_environment(system=None):
    env = os.environ.copy()
    # Respect standard loader overrides; optionally configure a machine-specific ICD.
    configured = (system or {}).get('vulkan_icd')
    if configured:
        if not Path(configured).is_file():
            raise FileNotFoundError(configured)
        env.pop('VK_DRIVER_FILES', None)
        env['VK_ICD_FILENAMES'] = configured
    return env


def simulator_environment(system=None):
    """UE is a native process, not a model/Pygame worker. Preserve proxy vars."""
    env = vulkan_environment(system)
    for key in ('SDL_VIDEODRIVER', 'SDL_AUDIODRIVER', 'PYTHONPATH', 'PYTHONHOME',
                'LD_PRELOAD', 'LD_LIBRARY_PATH', 'CONDA_PREFIX', 'CONDA_DEFAULT_ENV', 'CUDA_VISIBLE_DEVICES'):
        env.pop(key, None)
    return env


def check_simulator_project(system):
    project = Path(system['carla_project'])
    module = project.parent / 'Binaries/Linux/libUE4Editor-CarlaUE4.so'
    for path in (Path(system['ue_editor']), project, module):
        if not path.is_file():
            raise FileNotFoundError('CARLA startup asset missing: %s; check config/system.json' % path)
    boot = project.parent / 'Content/Carla/Maps' / (system['boot_map'] + '.umap')
    if not boot.is_file():
        raise FileNotFoundError('CARLA boot map missing: ' + str(boot))


def parse_vulkan_devices(text):
    devices = []
    for block in re.split(r'(?m)^GPU(\d+):[ \t]*$', text)[1:]:
        # Split output alternates numeric indices and their property blocks.
        if block.isdigit():
            devices.append({'adapter': int(block)})
        elif devices:
            match = re.search(r'deviceUUID\s*=\s*([0-9a-fA-F-]+)', block)
            if match:
                devices[-1]['uuid'] = 'GPU-' + match.group(1).lower()
    return [d for d in devices if 'uuid' in d]


def graphics_adapters(devices, system=None):
    try:
        result = subprocess.run(['vulkaninfo', '--summary'], env=vulkan_environment(system),
                                capture_output=True, text=True, check=True, timeout=30)
    except (OSError, subprocess.SubprocessError) as exc:
        raise RuntimeError('Cannot map Vulkan adapters; install vulkan-tools and a working NVIDIA Vulkan driver: ' + str(exc))
    mapping = {d['uuid'].lower(): d['adapter'] for d in parse_vulkan_devices(result.stdout)}
    for device in devices:
        if device['uuid'].lower() not in mapping:
            raise RuntimeError('GPU %s has no matching Vulkan device UUID; check driver/container GPU exposure' % device['uuid'])
    return mapping


def check_gpu(device, min_free_mib=8192, max_used_mib=1024):
    if device['free_mib'] < min_free_mib:
        raise RuntimeError('GPU %s (%s): only %s MiB free, requires at least %s MiB' %
                           (device['index'], device['name'], device['free_mib'], min_free_mib))
    if max_used_mib > 0 and device['used_mib'] > max_used_mib:
        raise RuntimeError('GPU %s already uses %s MiB (limit %s MiB); choose an idle GPU or explicitly adjust --max-used-memory-mib' %
                           (device['index'], device['used_mib'], max_used_mib))


def port_group(port):
    if not isinstance(port, int) or not 1024 <= port <= 65531:
        raise ValueError('CARLA base port must be between 1024 and 65531')
    return (port, port + 1, port + 4)


def check_ports(port, reuse_tcp=False):
    for number in port_group(port):
        # Bind wildcard addresses so another-interface listeners are also detected.
        for family, address in ((socket.AF_INET, '0.0.0.0'), (socket.AF_INET6, '::')):
            for kind in (socket.SOCK_STREAM, socket.SOCK_DGRAM):
                if family == socket.AF_INET6 and not socket.has_ipv6:
                    continue
                with socket.socket(family, kind) as probe:
                    # TIME_WAIT belongs to a closed connection, not a live
                    # server. A reusable TCP bind AND listen rejects real
                    # listeners without waiting for the kernel's close timer.
                    # UDP stays exclusive; never enable SO_REUSEPORT.
                    if reuse_tcp and kind == socket.SOCK_STREAM:
                        probe.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
                    if family == socket.AF_INET6:
                        probe.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 1)
                    try:
                        probe.bind((address, number))
                        if reuse_tcp and kind == socket.SOCK_STREAM:probe.listen(1)
                    except OSError as exc:
                        # IPv6 may be disabled on a host even when compiled into Python.
                        if family == socket.AF_INET6 and exc.errno in (97, 99):
                            continue
                        raise RuntimeError('Port %s is unavailable: %s' % (number, exc))


def check_disk(path, min_free_gib=10):
    probe = Path(path)
    while not probe.exists():
        probe = probe.parent
    free_gib = shutil.disk_usage(probe).free / 2 ** 30
    if free_gib < min_free_gib:
        raise RuntimeError('Only %.2f GiB free at %s; requires at least %.2f GiB' %
                           (free_gib, probe, min_free_gib))
    return free_gib


class ResourceLease:
    """Nonblocking locks shared by this user's RTB launchers; never stops other jobs."""
    def __init__(self, gpu_uuid, port):
        self.keys = ['gpu-' + re.sub(r'[^a-zA-Z0-9-]', '_', gpu_uuid)]
        self.keys += ['port-' + str(n) for n in port_group(port)]
        self.handles = []

    def __enter__(self):
        folder = Path(tempfile.gettempdir()) / ('roadtailbench-locks-' + str(os.getuid()))
        folder.mkdir(mode=0o700, exist_ok=True)
        try:
            for key in sorted(self.keys):
                handle = (folder / (key + '.lock')).open('a+')
                try:
                    fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    handle.close()
                    raise RuntimeError('Another RTB launcher holds resource ' + key)
                self.handles.append(handle)
            return self
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def __exit__(self, *_):
        for handle in reversed(self.handles):
            handle.close()
        self.handles = []


def prepare_resources(selector, port, system, output_root, min_free_mib=8192,
                      max_used_mib=1024, min_disk_gib=10, devices=None, adapters=None,reuse_tcp=False):
    device = resolve_gpu(selector, devices if devices is not None else discover_gpus())
    check_gpu(device, min_free_mib, max_used_mib)
    check_ports(port,reuse_tcp=reuse_tcp)
    free = check_disk(output_root, min_disk_gib)
    mapping = adapters if adapters is not None else graphics_adapters([device], system)
    device['graphics_adapter'] = mapping[device['uuid'].lower()]
    device['port'] = port
    device['ports'] = list(port_group(port))
    device['disk_free_gib'] = round(free, 2)
    return device
