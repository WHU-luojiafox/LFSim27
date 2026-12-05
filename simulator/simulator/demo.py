"""Build one physical tunnel and its matching HOLE semantic map."""
import math
import xml.etree.ElementTree as ET
import msgpack
from description.model import element, shape, values, positive


def generate(config, empty_world):
    sx, sy = config['size']; res = positive(config['resolution'], 'resolution')
    for value in (sx,sy,config['wall_height']):positive(value,'world dimensions')
    hole = config['hole']; x,y = hole['x'],hole['y']
    length,width,height,thickness = [positive(hole[k],k) for k in ('length','width','height','roof_thickness')]
    xmin,xmax,ymin,ymax = x-length/2,x+length/2,y-width/2,y+width/2
    if not (0 < xmin < xmax < sx and 0 < ymin < ymax < sy):raise ValueError('Tunnel must lie inside map')
    nx,ny = math.ceil(sx/res),math.ceil(sy/res)
    terrain=[];direction=[]
    for iy in range(ny):
        for ix in range(nx):
            px,py=(ix+.5)*res,(iy+.5)*res
            wall = ix in (0,nx-1) or iy in (0,ny-1) or (xmin<=px<=xmax and (py<ymin or py>ymax))
            terrain.append(1 if wall else 6 if xmin<=px<=xmax and ymin<=py<=ymax else 0)
            direction.append(0) # +x traversal axis
    packed=msgpack.packb(dict(width=nx,height=ny,resolution=res,terrain=bytes(terrain),direction=bytes(direction)))
    root=ET.fromstring(empty_world); world=root.find('world')
    points = []
    def box(name,position,dimensions):
        # Sample physical faces as the static reference for local-cloud subtraction.
        import itertools
        axes = [[position[i]-dimensions[i]/2 + dimensions[i]*j/max(1,math.ceil(dimensions[i]/res))
                 for j in range(max(1,math.ceil(dimensions[i]/res))+1)] for i in range(3)]
        for axis in range(3):
            for face in (axes[axis][0],axes[axis][-1]):
                grid = [([face] if i == axis else axes[i]) for i in range(3)]
                points.extend(itertools.product(*grid))
        model=element(world,'model',name=name);element(model,'static','true')
        element(model,'pose',values(position+[0,0,0]));link=element(model,'link',name='link')
        for kind in ('collision','visual'):shape(link,kind,[0]*6,('box',{'size':values(dimensions)}),[.4,.5,.6,1])
    wh=config['wall_height']
    box('lower_wall',[x,ymin/2,wh/2],[length,ymin,wh])
    box('upper_wall',[x,(ymax+sy)/2,wh/2],[length,sy-ymax,wh])
    box('tunnel_roof',[x,y,height+thickness/2],[length,width,thickness])
    for name,pos,dim in [('south',[sx/2,res/2,wh/2],[sx,res,wh]),('north',[sx/2,sy-res/2,wh/2],[sx,res,wh]),
                         ('west',[res/2,sy/2,wh/2],[res,sy,wh]),('east',[sx-res/2,sy/2,wh/2],[res,sy,wh])]:box(name,pos,dim)
    ET.indent(root)
    for ix in range(nx+1):
        for iy in range(ny+1): points.append((ix*res,iy*res,0.))
    pcd = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
           f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA ascii\n')
    pcd += ''.join(values(point)+'\n' for point in points)
    return ET.tostring(root,encoding='unicode'),packed,pcd
