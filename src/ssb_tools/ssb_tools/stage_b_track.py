"""Straight rail track: metric rail section, discrete sleepers and bounded collision geometry."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from .stage_b_scene import sub,box,cylinder,Mesh


RAIL_MATERIALS = {
    'head': ('0.48 0.51 0.54 1', .8, .3),
    'web': ('0.23 0.16 0.115 1', .4, .75),
    'foot': ('0.20 0.135 0.10 1', .4, .75),
}


def set_visual_material(visual, color, metalness=.0, roughness=.8):
    material = visual.find('material')
    if material is None:
        material = sub(visual, 'material')
    for field in ('ambient', 'diffuse'):
        element = material.find(field)
        if element is None:
            element = sub(material, field)
        element.text = color
    pbr = material.find('pbr')
    if pbr is not None:
        material.remove(pbr)
    metal = sub(sub(material, 'pbr'), 'metal')
    sub(metal, 'metalness', metalness)
    sub(metal, 'roughness', roughness)
    shadows = visual.find('cast_shadows')
    if shadows is None:
        shadows = sub(visual, 'cast_shadows')
    shadows.text = 'true'


def friction(collision,mu=1.0):
    surface=sub(collision,'surface');f=sub(surface,'friction');ode=sub(f,'ode')
    sub(ode,'mu',mu);sub(ode,'mu2',mu)
    # DART consumes Coulomb friction; ODE contact stiffness is deliberately not claimed.


def finish(link,metalness=.0,roughness=.8):
    for v in link.findall('visual'):
        mat=v.find('material');p=sub(sub(mat,'pbr'),'metal')
        sub(p,'metalness',metalness);sub(p,'roughness',roughness)
        sub(v,'cast_shadows','true')


def profile_mesh(path,profile,x0,x1):
    limits=dict(max_scene_vertices=10000,max_mesh_triangles=10000)
    area=sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(profile,profile[1:]+profile[:1]))
    if area>0: profile=list(reversed(profile))
    mesh=Mesh(path,dict(vertices=0,triangles=0),limits)
    # Profile runs clockwise when looking in +x, giving outward side faces.
    for a,b in zip(profile,profile[1:]+profile[:1]):
        mesh.quad([(x0,*a),(x1,*a),(x1,*b),(x0,*b)])
    centre=tuple(sum(p[i] for p in profile)/len(profile) for i in range(2))
    for a,b in zip(profile,profile[1:]+profile[:1]):
        mesh.quad([(x0,*centre),(x0,*a),(x0,*b),(x0,*centre)])
        mesh.quad([(x1,*centre),(x1,*b),(x1,*a),(x1,*centre)])
    mesh.close()


def replace_track(world,out,config,spec):
    """Remove any previous track and rail-top heightmaps, then append the current ones."""
    for model in list(world.findall('model')):
        if model.get('name')=='track' or model.get('name','').startswith('rail_surface_'):world.remove(model)
    for model in make_track(out,config,spec,with_surfaces=True):world.append(model)


def rail_profiles(width):
    """Cross-sections in lateral offset and height, shared by both alignments."""
    # 73 x 38 mm head with a 7.5 mm corner radius; top running plane remains z=0.
    r=.0075
    head=[(-width/2+r,0),(width/2-r,0),(width/2-r+r*.707,-r+r*.707),(width/2,-r),
          (width/2,-.0305),(width/2-r+r*.707,-.0305-r*.707),(width/2-r,-.038),
          (-width/2+r,-.038),(-width/2+r-r*.707,-.0305-r*.707),(-width/2,-.0305),
          (-width/2,-r),(-width/2+r-r*.707,-r+r*.707)]
    foot=[(-.075,-.176),(-.075,-.168),(-.020,-.153),(.020,-.153),(.075,-.168),(.075,-.176)]
    web=[(-.00825,-.038),(.00825,-.038),(.00825,-.153),(-.00825,-.153)]
    return [('head', head), ('web', web), ('foot', foot)]


def sleeper_parts(x0, x1, spacing, head_y):
    """Shared straight / curved sleeper and fastening geometry in its tangent frame."""
    if not math.isfinite(spacing) or spacing <= 0:
        raise ValueError('invalid sleeper spacing')
    for i in range(math.ceil((x1-x0) / spacing)):
        station = x0+(i+.5)*spacing
        if station+.12 > x1:
            break
        shade = .20+.012*math.sin(i*2.39996323)
        color = f'{shade*.98:.5f} {shade:.5f} {shade*.96:.5f} 1'
        yield i, station, f'sleeper_{i}', 'sleeper', 0., -.276, (.24, 2.1, .16), color
        for sign in (-1, 1):
            y, tag = sign*head_y, f'{i}_{sign}'
            yield i, station, 'rubber_'+tag, 'rubber', y, -.192, (.25, .20, .008), '0.065 0.065 0.060 1'
            yield i, station, 'plate_'+tag, 'plate', y, -.182, (.24, .19, .012), '0.21 0.22 0.23 1'
            for d in (-.086, .086):
                yield i, station, 'bolt_'+tag+str(d), 'bolt', y+d, -.168, (.010, .018), '0.26 0.25 0.23 1'
                yield i, station, 'clip_'+tag+str(d), 'clip', y+d*.84, -.163, (.055, .033, .009), '0.18 0.14 0.10 1'


def make_track(out,config,spec,with_surfaces=False):
    """Track model. With with_surfaces, return [track, *rail-top heightmap models]."""
    out=Path(out);folder=out/'track';folder.mkdir(exist_ok=True)
    t=spec['track'];x0=config['tunnel']['x_min_m'];x1=config['tunnel']['x_max_m'];length=x1-x0
    model=ET.Element('model',name='track');sub(model,'static','true')
    rails=sub(model,'link',name='rails');width=t['head_width_m'];gauge=t['gauge_m'];head_y=(gauge+width)/2
    from .rail_irregularity import write_heightmaps
    # Vertical irregularity (simulation truth): wheels run on native heightmaps; the flat
    # box keeps only the guide faces, its top below every rail-top point.
    surfaces=write_heightmaps(folder,config,[('left',head_y),('right',-head_y)],width)
    box_top=surfaces[1]['guide_box_top_m'] if surfaces else 0.
    if not surfaces:
        for stale in ('rail_profile.npz','rail_irregularity.json'):(folder/stale).unlink(missing_ok=True)
    for name, profile in rail_profiles(width):
        profile_mesh(folder/(name+'.obj'),profile,x0,x1)
    for side,sign in [('left',1),('right',-1)]:
        y=sign*head_y
        for name, material in RAIL_MATERIALS.items():
            v=sub(rails,'visual',name=side+'_'+name);sub(v,'pose',f'0 {y} 0 0 0 0')
            sub(sub(sub(v,'geometry'),'mesh'),'uri',str((folder/(name+'.obj')).resolve()))
            set_visual_material(v, *material)
        height=.038+box_top
        col=sub(rails,'collision',name=side+'_head');sub(col,'pose',f'{(x0+x1)/2} {y} {box_top-height/2:.12g} 0 0 0')
        sub(sub(sub(col,'geometry'),'box'),'size',f'{length} {width} {height:.12g}');friction(col,1.0)
    sleepers=sub(model,'link',name='sleepers')
    spacing=t.get('sleeper_spacing_m',.6)
    for _, station, name, part, y, z, size, color in sleeper_parts(x0, x1, spacing, head_y):
        pose = f'{station} {y} {z} 0 0 0'
        if part == 'bolt':
            cylinder(sleepers, name, pose, *size, color)
        else:
            box(sleepers, name, pose, ' '.join(map(str,size)), color)
    finish(sleepers)
    bed=sub(model,'link',name='bed')
    box(bed,'concrete_bed',f'{(x0+x1)/2} 0 -.466 0 0 0',f'{length} {t["bed_width_m"]} .22','0.27 0.28 0.27 1',True)
    box(bed,'foundation',f'{(x0+x1)/2} 0 -.6455 0 0 0',f'{length} {t["bed_width_m"]} .179','0.25 0.26 0.25 1')
    finish(bed)
    if with_surfaces:return [model,*(surfaces[0] if surfaces else [])]
    if surfaces:raise ValueError('irregular track needs its rail-top heightmaps: use replace_track')
    return model
