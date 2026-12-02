# -*- coding: utf-8 -*-
"""Independent numerical benchmark for the Gazebo v0.5.6 test scene.
Standard-library only; readings from same triangulated OBJ for both visual/collision.
Usage: python 09_measure_terrain_v056.py [--x 500 --y 800]
"""
import argparse, math
from pathlib import Path
MESH = Path(__file__).resolve().parent/'models'/'sadong_seabed_collision'/'meshes'/'sadong_seabed_clean.obj'
SCALE=3460.0
OFFSET_Z=-139.747789

def load_triangles():
    vertices=[];faces=[]
    with MESH.open('r', encoding='utf-8') as f:
        for line in f:
            if line.startswith('v '):
                _,x,y,z,*_=line.split()
                vertices.append((float(x)*SCALE,float(y)*SCALE,float(z)*SCALE+OFFSET_Z))
            elif line.startswith('f '):
                inds=[int(t.split('/')[0])-1 for t in line.split()[1:4]]
                faces.append(tuple(vertices[i] for i in inds))
    return faces

def probe(triangles,x,y):
    for idx,(a,b,c) in enumerate(triangles):
        ax,ay,az=a; bx,by,bz=b; cx,cy,cz=c
        if not(min(ax,bx,cx)-1e-8<=x<=max(ax,bx,cx)+1e-8 and min(ay,by,cy)-1e-8<=y<=max(ay,by,cy)+1e-8):continue
        denom=(by-cy)*(ax-cx)+(cx-bx)*(ay-cy)
        if abs(denom)<1e-10:continue
        l1=((by-cy)*(x-cx)+(cx-bx)*(y-cy))/denom
        l2=((cy-ay)*(x-cx)+(ax-cx)*(y-cy))/denom
        l3=1-l1-l2
        if min(l1,l2,l3)<-1e-8:continue
        # Plane z = p*x + q*y + h, normal from cross product
        ux,uy,uz=bx-ax,by-ay,bz-az
        vx,vy,vz=cx-ax,cy-ay,cz-az
        nx=uy*vz-uz*vy;ny=uz*vx-ux*vz;nz=ux*vy-uy*vx
        if abs(nz)<1e-10:continue
        p=-nx/nz;q=-ny/nz
        angle=math.degrees(math.atan(math.hypot(p,q)))
        return {'z':l1*az+l2*bz+l3*cz,'grad_x':p,'grad_y':q,
                'slope_deg':angle,'slope_pct':math.hypot(p,q)*100,'triangle':idx,
                'downhill_xy':(-p,-q)}
    return None

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--x',type=float)
    ap.add_argument('--y',type=float)
    ap.add_argument('--z',type=float,help='measured center Z from Gazebo')
    ap.add_argument('--radius',type=float,default=2.0,help='sphere radius in meters (default 2)')
    a=ap.parse_args()
    if (a.x is None)!=(a.y is None):ap.error('Provide --x and --y together')
    tris=load_triangles()
    print('OBJ triangles:',len(tris),'scale:',SCALE,'Z offset:',OFFSET_Z)
    samples=[('SPHERE_ROLL_MAGENTA',500,800),('BOX_GRIP_CYAN',550,800),('SPHERE_OUTSIDE_YELLOW',1900,800)]
    if a.x is not None:samples=[('MEASURED_POSITION',a.x,a.y)]
    for name,x,y in samples:
        r=probe(tris,x,y)
        print('\nMODEL:',name,'XY:',(x,y))
        if r is None:
            print('  NO TRIANGULATED SURFACE AT XY (edge or NoData)')
            continue
        print('  bed Z: %.3f m, slope: %.3f deg (%.3f%%)'%(r['z'],r['slope_deg'],r['slope_pct']))
        print('  dz/dx: %.5f; dz/dy: %.5f'%(r['grad_x'],r['grad_y']))
        print('  downhill direction (X,Y): (%.4f, %.4f)'%r['downhill_xy'])
        if 'SPHERE' in name or name=='MEASURED_POSITION':
            expected=r['z']+a.radius
            print('  approx sphere CENTER Z for radius %.2f: %.3f m'%(a.radius,expected))
            if a.z is not None:
                print('  measured center Z: %.3f; residual: %+.3f m'%(a.z,a.z-expected))
                print('  NOTE: residual is approximate; rolling/edge contacts require separate checks')
        elif name=='BOX_GRIP_CYAN':
            print('  approx box center Z >= %.3f m (base 2m below center, varies with slope)'%(r['z']+2.0))
    print('\nCAUTION: This tests OBJ-local geometry and collision consistency only; vertical survey datum is unverified.')
if __name__=='__main__':main()
