"""Startup VRAM headroom and backwards-compatible explicit used limits."""
import pytest

from rtb_resources import check_gpu


def test_disabled_used_ceiling_still_enforces_free_headroom():
    device = dict(index=0, name='48 GiB GPU', used_mib=38000, free_mib=10240)
    check_gpu(device, 10240, 0)
    with pytest.raises(RuntimeError, match='only 10239 MiB free'):
        check_gpu(dict(device, free_mib=10239), 10240, 0)
    with pytest.raises(RuntimeError, match='already uses'):
        check_gpu(device, 10240, 20480)
