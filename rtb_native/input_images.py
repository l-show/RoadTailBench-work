"""Optional all-input-camera JPEG capture; synchronous writes, no image queue."""
from pathlib import Path
import re


class InputImageWriter:
    def __init__(self, output, enabled=False):
        self.directory=Path(output)/'input_images'
        self.enabled=enabled
        self.count=0
        self.last={}
        self.cameras={}
        self.saved={}

    def configure(self, specs):
        self.cameras={spec['id']:dict(spec) for spec in specs if spec['type']=='sensor.camera.rgb'}

    def write_bundle(self, data):
        if not self.enabled:return
        missing=set(self.cameras)-set(data)
        if missing:raise RuntimeError('Missing input cameras for capture: '+', '.join(sorted(missing)))
        tags=self.cameras or [tag for tag,(_,value) in data.items() if getattr(value,'ndim',0)==3]
        for tag in tags:
            frame,value=data[tag]
            self.write(tag,frame,value)

    def write(self, tag, frame, image):
        if not self.enabled or self.last.get(tag)==frame:return
        import numpy as np
        from PIL import Image
        array=np.asarray(image)
        if array.ndim!=3 or array.shape[2] not in (3,4):raise ValueError('Expected BGR/BGRA camera input')
        if not re.fullmatch(r'[A-Za-z0-9_.-]+',str(tag)):raise ValueError('Unsafe camera ID')
        folder=self.directory/str(tag);folder.mkdir(parents=True,exist_ok=True)
        # Save full native resolution; no sharpening/upscaling or neural-input
        # mutation. Synchronous single-image encoding bounds memory and applies
        # backpressure instead of accumulating frames during slow disk writes.
        rgb=np.ascontiguousarray(array[:,:,:3][:,:,::-1])
        with Image.fromarray(rgb) as encoded:
            encoded.save(folder/('%010d.jpg'%frame),format='JPEG',quality=95,subsampling=0,optimize=False)
        self.last[tag]=frame;self.count+=1
        camera=self.saved.setdefault(tag,dict(saved_images=0,width=int(array.shape[1]),height=int(array.shape[0])))
        camera['saved_images']+=1

    def manifest(self):
        return dict(enabled=self.enabled,saved_images=self.count,path=str(self.directory),
            format='RGB JPEG',extension='.jpg',quality=95,chroma_subsampling='4:4:4',resize=False,
            cameras={tag:dict(spec=self.cameras.get(tag),**self.saved.get(tag,dict(saved_images=0)))
                     for tag in sorted(set(self.cameras)|set(self.saved))},
            missing_cameras=sorted(set(self.cameras)-set(self.saved)) if self.enabled else [],
            buffering='synchronous one-image write; no frame history or background encoding queue',
            stage='all declared RGB camera inputs before neural preprocessing; warmup excluded',default_enabled=False)
