"""PLATEAU CityGML buildings (LOD2, with textures) as local-metre polygons.

Project PLATEAU (MLIT Japan) 3D city models: ``udx/bldg/*_bldg_6697_op.gml``, coordinates in
JGD2011 geographic (EPSG:6697: latitude, longitude, ellipsoidal height). ``load_buildings``
returns each building's polygons in a local frame (x east, y north, metres from an origin,
z up from the building's lowest point), with the texture image and coordinates of each ring
when the GML's appearance has one. A building without LOD2 falls back to its LOD1 solid.
"""

from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

GML = '{http://www.opengis.net/gml}'
BLDG = '{http://www.opengis.net/citygml/building/2.0}'
APP = '{http://www.opengis.net/citygml/appearance/2.0}'
CORE = '{http://www.opengis.net/citygml/2.0}'


def to_local(lat: np.ndarray, lon: np.ndarray, lat0: float, lon0: float
             ) -> tuple[np.ndarray, np.ndarray]:
    """Equirectangular metres around (lat0, lon0): enough for a few kilometres."""
    return ((lon - lon0) * math.cos(math.radians(lat0)) * 111320.0, (lat - lat0) * 110574.0)


def _textures(root: ET.Element) -> dict[str, tuple[str, np.ndarray]]:
    """ring gml:id -> (image path relative to the GML, uv (n, 2))."""
    out = {}
    for tex in root.iter(APP + 'ParameterizedTexture'):
        uri = tex.findtext(APP + 'imageURI')
        for target in tex.iter(APP + 'target'):
            for tc in target.iter(APP + 'TexCoordList'):
                for coords in tc.findall(APP + 'textureCoordinates'):
                    ring = coords.get('ring', '').lstrip('#')
                    uv = np.array(coords.text.split(), float).reshape(-1, 2)
                    out[ring] = (uri, uv)
    return out


def load_buildings(gml: Path, lat0: float, lon0: float) -> list[dict]:
    """Return buildings: {'id', 'height', 'polygons': [{'xyz', 'kind', 'image', 'uv'}]}."""
    root = ET.parse(gml).getroot()
    textures = _textures(root)
    buildings = []
    for b in root.iter(BLDG + 'Building'):
        polys = []
        for kind in ('RoofSurface', 'WallSurface', 'GroundSurface', 'OuterCeilingSurface',
                     'OuterFloorSurface', 'ClosureSurface'):
            for surf in b.iter(BLDG + kind):
                for poly in surf.iter(GML + 'Polygon'):
                    polys.append((kind, poly))
        if not polys:
            solid = b.find(f'{BLDG}lod1Solid')
            if solid is not None:
                polys = [('LOD1', p) for p in solid.iter(GML + 'Polygon')]
        out = []
        for kind, poly in polys:
            ring = poly.find(f'{GML}exterior/{GML}LinearRing')
            if ring is None:
                continue
            pos = np.array(ring.findtext(GML + 'posList').split(), float).reshape(-1, 3)
            x, y = to_local(pos[:, 0], pos[:, 1], lat0, lon0)
            image, uv = textures.get(ring.get(GML + 'id'), (None, None))
            out.append({'xyz': np.stack([x, y, pos[:, 2]], 1), 'kind': kind,
                        'image': image, 'uv': uv})
        if not out:
            continue
        z0 = min(p['xyz'][:, 2].min() for p in out)
        for p in out:
            p['xyz'][:, 2] -= z0
        buildings.append({'id': b.get(GML + 'id'), 'polygons': out,
                          'height': max(p['xyz'][:, 2].max() for p in out)})
    return buildings


def mesh_origin(gml: Path) -> tuple[float, float]:
    """The south-west corner of the GML's third-level mesh (its file name's 8 digits)."""
    code = Path(gml).name[:8]
    lat = int(code[0:2]) / 1.5 + int(code[4]) / 12 + int(code[6]) / 120
    lon = 100 + int(code[2:4]) + int(code[5]) / 8 + int(code[7]) / 80
    return lat, lon


def load_roads(gml: Path, lat0: float, lon0: float) -> list[np.ndarray]:
    """Return the road areas (PLATEAU tran:Road LOD1 surfaces) as (n, 2) local polygons."""
    root = ET.parse(gml).getroot()
    out = []
    for road in root.iter('{http://www.opengis.net/citygml/transportation/2.0}Road'):
        for poly in road.iter(GML + 'Polygon'):
            ring = poly.find(f'{GML}exterior/{GML}LinearRing')
            if ring is None:
                continue
            pos = np.array(ring.findtext(GML + 'posList').split(), float).reshape(-1, 3)
            x, y = to_local(pos[:, 0], pos[:, 1], lat0, lon0)
            out.append(np.stack([x, y], 1))
    return out
