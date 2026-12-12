"""Downloaded sim assets (CC0 skies and ground textures) and their provenance (T8d).

Everything is fetched from Poly Haven (https://polyhaven.com/license: assets are CC0, no attribution
required) into a cache OUTSIDE the repository, `~/.cache/uamc` or `$UAMC_CACHE_DIR`, so no third-party
image is committed. Each asset fetched adds a record to the cache's manifest (source page, file URLs,
SHA-256, licence), and the dataset generator copies the records of the assets a dataset used into its
`sessions.json`. Only these tiny, 1k-resolution files are used: skies are background pictures, ground
textures tile.
"""
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import urllib.request

LICENCE = 'CC0 1.0'
BASE = 'https://dl.polyhaven.org/file/ph-assets'
RESOLUTION = '1k'
ID_PATTERN = re.compile(r'^[a-z0-9_]+$')
TEXTURE_MAPS = ('diff', 'nor_gl', 'rough')     # the OpenGL normal map is the one ogre2 reads correctly

# Skies picked for variety, by Poly Haven id: open-air skies with and without a horizon, and indoor halls
# like the competition venue. Each id was checked against the Poly Haven API (CC0 HDRIs).
SKIES = ('abandoned_parking', 'kloppenheim_06_puresky', 'overcast_soil_puresky', 'qwantani_dusk_2_puresky',
         'empty_warehouse_01', 'industrial_workshop_foundry', 'photo_studio_01', 'small_hangar_01')


def cache_root():
    override = os.environ.get('UAMC_CACHE_DIR')
    return Path(override) if override else Path.home() / '.cache' / 'uamc'


def hdri_url(asset_id, resolution=RESOLUTION):
    return f'{BASE}/HDRIs/hdr/{resolution}/{asset_id}_{resolution}.hdr'


def texture_url(asset_id, map_name, resolution=RESOLUTION):
    return f'{BASE}/Textures/jpg/{resolution}/{asset_id}/{asset_id}_{map_name}_{resolution}.jpg'


def download(url, destination):
    request = urllib.request.Request(url, headers={'User-Agent': 'uamc-sim-assets'})
    with urllib.request.urlopen(request, timeout=60) as response, open(destination, 'wb') as out:
        out.write(response.read())


class Cache:
    def __init__(self, root=None, fetch=download):
        self.root = Path(root) if root is not None else cache_root()
        self.fetch = fetch

    def _manifest_path(self):
        return self.root / 'manifest.json'

    def manifest(self):
        path = self._manifest_path()
        return json.loads(path.read_text()) if path.is_file() else {}

    def _record(self, key, source, files):
        manifest = self.manifest()
        manifest[key] = {
            'source': source, 'licence': LICENCE, 'provider': 'Poly Haven',
            'fetched': datetime.now(timezone.utc).strftime('%Y-%m-%d'),
            'files': [{'url': url, 'file': str(path.relative_to(self.root)),
                       'sha256': hashlib.sha256(path.read_bytes()).hexdigest()} for url, path in files]}
        self.root.mkdir(parents=True, exist_ok=True)
        self._manifest_path().write_text(json.dumps(manifest, indent=1, sort_keys=True) + '\n')

    def _get(self, url, path):
        if path.is_file():
            return
        path.parent.mkdir(parents=True, exist_ok=True)
        partial = path.with_name(path.name + '.part')
        try:
            self.fetch(url, partial)
            partial.replace(path)
        finally:
            partial.unlink(missing_ok=True)

    @staticmethod
    def _check(asset_id):
        if not ID_PATTERN.match(asset_id):
            raise ValueError(f'Not a Poly Haven asset id: {asset_id!r}')

    def ensure_hdri(self, asset_id):
        self._check(asset_id)
        path = self.root / 'hdri' / f'{asset_id}_{RESOLUTION}.hdr'
        url = hdri_url(asset_id)
        self._get(url, path)
        self._record(f'hdri/{asset_id}', f'https://polyhaven.com/a/{asset_id}', [(url, path)])
        return path

    def ensure_texture(self, asset_id):
        """{map name: path} of the diffuse, normal (OpenGL) and roughness maps."""
        self._check(asset_id)
        files = {}
        for name in TEXTURE_MAPS:
            path = self.root / 'ground' / asset_id / f'{asset_id}_{name}_{RESOLUTION}.jpg'
            self._get(texture_url(asset_id, name), path)
            files[name] = path
        self._record(f'ground/{asset_id}', f'https://polyhaven.com/a/{asset_id}',
                     [(texture_url(asset_id, n), p) for n, p in files.items()])
        return files

    def provenance(self, keys):
        manifest = self.manifest()
        return {key: manifest[key] for key in keys if key in manifest}
