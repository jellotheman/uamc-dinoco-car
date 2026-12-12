"""Equirectangular panorama (.hdr, .exr, .jpg, .png) to the cube-map DDS that Gazebo's ogre2 skybox reads.

gz-sim 8 ignores `<sky><cubemap_uri>`; gz-rendering 8 loads a texture named `skybox.dds` from its resource
path (see `backdrop.make_sky_media`). The file is an uncompressed 8-bit BGRA legacy DDS cube map (caps2
0xFE00, six faces in the order +X -X +Y -Y +Z -Z). HDR input is Reinhard tone-mapped and gamma-encoded:
the sky is a background picture only, it does not light the scene.

Axes, measured on gz-rendering 8.2.3 rather than assumed: with the camera looking along world +X in a Z-up
world, cube (X, Y, Z) is world (forward, left, DOWN). So the image centre lands on +X, the image's right
edge on -Y, and the top of the picture on the cube's -Z face. `yaw_rad` turns the backdrop about the
vertical axis (one fixed backdrop per Gazebo process: a skybox cannot turn per frame).

    python3 -m uamc_sim.equirect2dds SRC DST [SIZE]
"""
import os
from pathlib import Path
import struct
import sys

os.environ.setdefault('OPENCV_IO_ENABLE_OPENEXR', '1')
import cv2  # noqa: E402  (after the OpenEXR switch)
import numpy as np  # noqa: E402

FACE_SIZE = 512


def cube_faces(image, size, yaw_rad=0.0):
    height, width = image.shape[:2]
    axis = (np.arange(size) + 0.5) / size * 2 - 1
    u, v = np.meshgrid(axis, axis)
    one = np.ones_like(u)
    directions = [(one, -v, -u), (-one, -v, u), (u, one, v), (u, -one, -v), (u, -v, one), (-u, -v, -one)]
    faces = []
    for x, y, z in directions:
        norm = np.sqrt(x * x + y * y + z * z)
        lon = -np.arctan2(y / norm, x / norm) + yaw_rad
        lat = np.arcsin(-z / norm)
        map_x = ((lon / (2 * np.pi) + 0.5) * width).astype(np.float32) % width
        map_y = ((0.5 - lat / np.pi) * height).astype(np.float32)
        faces.append(cv2.remap(image, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE))
    return faces


def dds_header(size):
    header = b'DDS ' + struct.pack('<7I', 124, 0x100F, size, size, size * 4, 0, 1) + b'\0' * 44
    header += struct.pack('<8I', 32, 0x41, 0, 32, 0xFF0000, 0xFF00, 0xFF, 0xFF000000)
    header += struct.pack('<5I', 0x1008, 0xFE00, 0, 0, 0)
    assert len(header) == 128
    return header


def convert(source, destination, size=FACE_SIZE, exposure=1.0, yaw_rad=0.0):
    source = Path(source)
    image = cv2.imread(str(source), cv2.IMREAD_UNCHANGED)
    if image is None:
        raise ValueError(f'Cannot read the panorama {source}')
    if image.ndim == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    image = image[:, :, :3].astype(np.float32)
    if source.suffix.lower() in ('.hdr', '.exr'):
        image = image * exposure
        image = image / (1 + image)                 # Reinhard
        image = np.clip(image, 0, 1) ** (1 / 2.2)
    else:
        image = image / 255.0
    with open(destination, 'wb') as out:
        out.write(dds_header(size))
        for face in cube_faces(image, size, yaw_rad):
            face8 = (np.clip(face, 0, 1) * 255 + 0.5).astype(np.uint8)    # OpenCV is BGR: BGRA as-is
            out.write(np.dstack([face8, np.full(face8.shape[:2], 255, np.uint8)]).tobytes())


def main(argv=None):
    args = argv if argv is not None else sys.argv[1:]
    convert(args[0], args[1], int(args[2]) if len(args) > 2 else FACE_SIZE)


if __name__ == '__main__':
    main()
