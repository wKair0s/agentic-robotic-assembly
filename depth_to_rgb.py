"""Register captured depth to an undistorted RGB image using Camport4."""
import argparse
import ctypes as c
import json
import os
from pathlib import Path
import numpy as np
from PIL import Image

F9, F16, F12 = c.c_float * 9, c.c_float * 16, c.c_float * 12
class Calibration(c.Structure):
    _fields_ = [('width', c.c_int32), ('height', c.c_int32), ('intrinsic', F9),
                ('extrinsic', F16), ('distortion', F12)]
class ImageData(c.Structure):
    _fields_ = [('timestamp', c.c_uint64), ('index', c.c_int32), ('status', c.c_int32),
                ('component', c.c_uint32), ('size', c.c_int32), ('buffer', c.c_void_p),
                ('width', c.c_int32), ('height', c.c_int32), ('format', c.c_uint32),
                ('reserved', c.c_int32 * 9)]
def calibration(info):
    return Calibration(info['width'], info['height'], F9(*info['intrinsics']),
                       F16(*info['sdk_extrinsic']), F12(*info['distortion']))
def process(folder, previews=True):
    folder = folder.resolve()
    meta = json.loads((folder / 'capture.json').read_text(encoding='utf-8'))
    d, r = meta['depth'], meta['rgb']
    depth = np.fromfile(folder / 'depth16.raw', dtype='<u2').reshape(d['height'], d['width'])
    rgb = np.ascontiguousarray(Image.open(folder / 'rgb.ppm').convert('RGB'))
    dc, rc = calibration(d), calibration(r)
    sdk = Path(__file__).resolve().parent.parent / 'camport4/lib/win/hostapp/x64'
    with os.add_dll_directory(str(sdk)):
        lib = c.CDLL(str(sdk / 'tyimgproc.dll'))
        def undistort(array, cal, pixfmt):
            result = np.zeros_like(array)
            src, dst = ImageData(), ImageData()
            for item, data in [(src, array), (dst, result)]:
                item.width, item.height, item.size, item.format = data.shape[1], data.shape[0], data.nbytes, pixfmt
                item.buffer = data.ctypes.data
            fn = lib.TYUndistortImage
            fn.argtypes = [c.POINTER(Calibration), c.POINTER(ImageData), c.c_void_p, c.POINTER(ImageData), c.c_int]
            fn.restype = c.c_int
            status = fn(c.byref(cal), c.byref(src), None, c.byref(dst), 0)
            if status: raise RuntimeError(f'TYUndistortImage failed: {status}')
            return result
        rgb_undistorted = undistort(rgb, rc, 0x02180014)
        if any(abs(v) > 1e-9 for v in d['distortion']):
            depth = undistort(depth, dc, 0x011000B8)
        mapped = np.zeros((r['height'], r['width']), dtype=np.uint16)
        fn = lib.TYMapDepthImageToColorCoordinate
        fn.argtypes = [c.POINTER(Calibration), c.c_uint32, c.c_uint32, c.c_void_p,
                       c.POINTER(Calibration), c.c_uint32, c.c_uint32, c.c_void_p, c.c_float]
        fn.restype = c.c_int
        status = fn(c.byref(dc), d['width'], d['height'], depth.ctypes.data, c.byref(rc),
                    r['width'], r['height'], mapped.ctypes.data, meta['depth_scale_mm'])
        if status: raise RuntimeError(f'TYMapDepthImageToColorCoordinate failed: {status}')
    Image.fromarray(rgb_undistorted).save(folder / 'rgb_undistorted.png')
    Image.fromarray(mapped).save(folder / 'depth_on_rgb16.png')
    valid = mapped > 0
    if previews:
        Image.fromarray((valid * 255).astype('uint8')).save(folder / 'depth_on_rgb_mask.png')
        overlay = rgb_undistorted.copy()
        overlay[valid] = (overlay[valid].astype(np.uint16) * 0.45 + np.array([0, 255, 255]) * 0.55).astype(np.uint8)
        Image.fromarray(overlay).save(folder / 'depth_on_rgb_overlay.png')
    result = {'rgb_frame': 'undistorted RGB image', 'depth_units_mm_per_count': meta['depth_scale_mm'],
              'rgb_size': [r['width'], r['height']], 'valid_pixels': int(valid.sum()),
              'valid_fraction': round(float(valid.mean()), 5),
              'caveat': 'Mapped pixels can be correlated, missing, occluded or displaced; validate registration.'}
    (folder / 'depth_on_rgb_info.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2))
if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folder', type=Path)
    parser.add_argument('--no-previews', action='store_true')
    args = parser.parse_args()
    process(args.folder, previews=not args.no_previews)
