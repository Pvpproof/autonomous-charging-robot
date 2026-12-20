"""Navigation only. Keep the saved map, AMCL and laser scan matching unchanged."""
import json
from math import cos, sin, isfinite
import re

from charging_robot.paths import PROJECT_ROOT


def _profile(path):
    """Local map fingerprint and horizontal runs of 5 cm cells in map coordinates."""
    if not path.exists():
        return '', ()
    data = json.loads(path.read_text(encoding='utf-8'))
    sha = data['map_sha256']
    band = tuple(tuple(row) for row in data['rectangles_m'])
    if not re.fullmatch('[a-f0-9]{64}', sha) or not band:
        raise ValueError('短墙配置需要地图指纹和禁行区域')
    for left, bottom, right, top in band:
        width = (right-left)*20
        if not (all(map(isfinite,(left,bottom,right,top))) and round(width)>0 and
                abs(width-round(width))<1e-6 and abs(top-bottom-.05)<1e-6):
            raise ValueError('禁行区域必须按 5 厘米栅格逐行配置')
    return sha, band


MAP_SHA, _BAND = _profile(PROJECT_ROOT/'config/wall_band.json')


def rectangles(map_sha):
    return _BAND if map_sha == MAP_SHA else ()


def cell_centers():
    return [coord for left,bottom,right,top in _BAND for i in range(round((right-left)*20))
            for coord in (left+(i+.5)*.05, (bottom+top)/2)]


def conflicts(map_sha, pose):
    """Oriented base rectangle vs. closed forbidden cells, including Nav2's 1 cm padding."""
    if map_sha != MAP_SHA or pose is None:
        return False
    x,y,yaw = pose
    c,s = cos(yaw),sin(yaw)
    # Factory bounds [-.15, .67] x [-.38, .38] about base_footprint.
    x += .26*c
    y += .26*s
    for left,bottom,right,top in _BAND:
        hx,hy = (right-left)/2,(top-bottom)/2
        dx,dy = (left+right)/2-x,(bottom+top)/2-y
        if (abs(dx) <= hx+.42*abs(c)+.39*abs(s) and
            abs(dy) <= hy+.42*abs(s)+.39*abs(c) and
            abs(dx*c+dy*s) <= .42+hx*abs(c)+hy*abs(s) and
            abs(dy*c-dx*s) <= .39+hx*abs(s)+hy*abs(c)):
            return True
    return False


def navigation_parameters(source, map_file, expected_sha=''):
    """Leave /map, localization and all other map profiles alone."""
    import atexit
    import tempfile
    import yaml
    from charging_robot.shared.model import MapDocument
    if not expected_sha and not MAP_SHA:
        return str(source)
    sha = MapDocument.load(map_file).fingerprint
    if expected_sha and expected_sha != sha:
        raise RuntimeError('当前地图文件与面板加载时不同，请重新加载地图')
    if sha != MAP_SHA:
        return str(source)
    config = yaml.safe_load(source.read_bytes())
    for name in ('global_costmap', 'local_costmap'):
        p = config[name][name]['ros__parameters']
        if p['global_frame'] != 'map' or p['resolution'] != .05:
            raise RuntimeError('短墙禁行带需要 map 坐标系和 5 厘米栅格')
        plugins = p['plugins']
        plugins.insert(plugins.index('inflation_layer'), 'charging_wall')
        p['charging_wall'] = dict(plugin='charging_wall_layer::WallBand', centers=cell_centers())
    # The composed Nav2 bringup consumes this file asynchronously.
    out = tempfile.NamedTemporaryFile('w', prefix='charging-wall-', suffix='.yaml')
    atexit.register(out.close)
    yaml.safe_dump(config, out, sort_keys=False)
    out.flush()
    return out.name
