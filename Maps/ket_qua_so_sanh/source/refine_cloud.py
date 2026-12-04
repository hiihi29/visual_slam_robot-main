"""Compare RTAB-Map pose variants, then fuse depth supported by other views.

Usage: python3 refine_cloud.py BAG_OUTPUT RESULT_DIR [alternative_poses.txt ...]
BAG_OUTPUT contains frames.bin, calibration.json and ket_qua/ban_do_poses.txt.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def camera_poses(rows, extrinsic):
    transforms = np.tile(np.eye(4), (len(rows), 1, 1))
    transforms[:, :3, :3] = Rotation.from_quat(rows[:, 4:8]).as_matrix()
    transforms[:, :3, 3] = rows[:, 1:4]
    return transforms @ extrinsic


def transform(xyz, pose):
    return xyz @ pose[:3, :3].T + pose[:3, 3]


def unproject(uv, z, K):
    return np.column_stack(((uv[:, 0]-K[0, 2])*z/K[0, 0],
                            (uv[:, 1]-K[1, 2])*z/K[1, 1], z))


def depths(frame, uv, K):
    x, y = uv.T.round().astype(int)
    d = frame['depth']
    h, w = d.shape
    x = x.clip(2, w-3)
    y = y.clip(2, h-3)
    z = d[y, x].astype('f4')*.001
    ok = (z > .25) & (z < 4)
    for dx, dy in ((2,0),(-2,0),(0,2),(0,-2)):
        ok &= abs(z-d[y+dy, x+dx]*.001) < .045
    return unproject(uv, z, K), ok


def nearby(poses):
    positions = poses[:, :3, 3]
    directions = poses[:, :3, 2]
    dist = np.linalg.norm(positions[:, None]-positions, axis=2)
    cos_angle = directions @ directions.T
    return dist, cos_angle


def check_pairs(frames, indices, K, poses):
    # The same RGB correspondences and depth values score every candidate.
    # RANSAC tests rigidity in the two local camera frames, independently
    # of any candidate trajectory.
    sift = cv2.SIFT_create(nfeatures=650)
    features = {}
    def get(i):
        if i not in features:
            frame = frames[indices[i]]
            key, desc = sift.detectAndCompute(cv2.cvtColor(frame['rgb'], cv2.COLOR_RGB2GRAY), None)
            uv = np.array([k.pt for k in key], dtype='f4').reshape(-1, 2)
            xyz, ok = depths(frame, uv, K)
            features[i] = (xyz, desc, ok)
        return features[i]
    neighborhoods = [nearby(p) for p in poses.values()]
    pairs = set()
    for i in range(0, len(indices)-2, 2):
        pairs.add((i, i+1))
        for dist, angle in neighborhoods:
            candidates = np.flatnonzero((abs(np.arange(len(indices))-i)>18) &
                                         (dist[i]<1.8) & (angle[i]>.75))
            if len(candidates):
                j = candidates[np.argmin(dist[i,candidates]+1-angle[i,candidates])]
                pairs.add(tuple(sorted((i, j))))
    scores = {name: [] for name in poses}
    revisit_scores = {name: [] for name in poses}
    matcher = cv2.BFMatcher(cv2.NORM_L2)
    cv2.setRNGSeed(42)
    for i, j in sorted(pairs):
        a, da, oka = get(i)
        b, db, okb = get(j)
        if da is None or db is None or len(db)<2:
            continue
        matches = [(m.queryIdx, m.trainIdx) for m,n in matcher.knnMatch(da, db, k=2)
                   if m.distance < .69*n.distance and oka[m.queryIdx] and okb[m.trainIdx]]
        if len(matches)<14:
            continue
        ia, ib = np.array(matches).T
        # Use one observation of each target feature.
        _, unique = np.unique(ib, return_index=True)
        a, b = a[ia[unique]], b[ib[unique]]
        if len(a)<14:
            continue
        # Three-point rigid hypotheses; no relative scale or shear.
        rng = np.random.default_rng(i*len(indices)+j)
        best = np.zeros(len(a), dtype=bool)
        for _ in range(72):
            subset = rng.choice(len(a), 3, replace=False)
            aa, bb = a[subset], b[subset]
            u, _, vt = np.linalg.svd((aa-aa.mean(0)).T @ (bb-bb.mean(0)))
            if np.linalg.det(u@vt)<0:
                u[:,-1] *= -1
            aligned = (a-aa.mean(0))@(u@vt)+bb.mean(0)
            good = np.linalg.norm(aligned-b, axis=1)<.045
            if good.sum()>best.sum():
                best = good
        if best.sum()<14 or best.mean()<.55:
            continue
        for name, ps in poses.items():
            error = np.linalg.norm(transform(a[best],ps[i])-transform(b[best],ps[j]), axis=1)
            scores[name].append(float(np.median(error)))
            if j-i>18:revisit_scores[name].append(float(np.median(error)))
    return {name: {'pairs':len(vals), 'median_cm':float(np.median(vals)*100),
                   'p90_cm':float(np.percentile(vals,90)*100),
                   'revisit_pairs':len(revisit_scores[name]),
                   'revisit_median_cm':float(np.median(revisit_scores[name])*100) if revisit_scores[name] else None,
                   'revisit_p90_cm':float(np.percentile(revisit_scores[name],90)*100) if revisit_scores[name] else None}
            for name,vals in scores.items() if vals}


def fuse(frames, indices, K, poses):
    h,w = frames.dtype['depth'].shape
    y,x = np.mgrid[3:h-3:4,3:w-3:4]
    uv = np.column_stack((x.ravel(),y.ravel()))
    dist, angle = nearby(poses)
    inverse = np.linalg.inv(poses)
    chunks = []
    for i, pose in enumerate(poses):
        frame = frames[indices[i]]
        xyz, ok = depths(frame, uv, K)
        xyz = transform(xyz[ok], pose)
        rgb = frame['rgb'][y.ravel()[ok],x.ravel()[ok]]
        candidates = np.flatnonzero((dist[i]>.10) & (dist[i]<1.8) & (angle[i]>.62))
        order = candidates[np.argsort(dist[i,candidates]+1-angle[i,candidates])]
        refs = []
        for j in order:
            if all(dist[j,k]>.08 for k in refs):
                refs.append(j)
            if len(refs)==20:
                break
        support = np.zeros(len(xyz), dtype=int)
        conflict = np.zeros_like(support)
        for j in refs:
            local = transform(xyz,inverse[j])
            z = local[:,2]
            u = np.rint(K[0,0]*local[:,0]/np.maximum(z,.01)+K[0,2]).astype(int)
            v = np.rint(K[1,1]*local[:,1]/np.maximum(z,.01)+K[1,2]).astype(int)
            visible = (z>.25)&(z<4)&(u>=0)&(u<w)&(v>=0)&(v<h)
            seen = frames[indices[j]]['depth'][v[visible],u[visible]]*.001
            delta = seen-z[visible]
            tol = .028+.006*z[visible]**2
            support[visible] += (seen>.25)&(abs(delta)<tol)
            conflict[visible] += (seen>.25)&(seen<4)&(delta>2*tol)
        keep = (support>=2)&(support>=2*conflict)
        if np.any(keep):
            chunks.append(np.column_stack((xyz[keep], rgb[keep])).astype('f4'))
    if not chunks:
        return np.empty((0,6),dtype='f4')
    sample = np.concatenate(chunks)
    # Average positions and colors within each 2.5 cm voxel.
    cells = np.floor(sample[:,:3]/.025).astype('i4')
    cells -= cells.min(0)
    keys = np.ravel_multi_index(cells.T, tuple(cells.max(0)+1))
    _, group, counts = np.unique(keys, return_inverse=True, return_counts=True)
    return np.column_stack([np.bincount(group, weights=col)/counts for col in sample.T])



def reject_free_space(xyz, frames, indices, poses, K):
    # A closer measured surface can hide a point. Count a contradiction only
    # when the entire 7x7 patch measures a surface behind the candidate.
    support = np.zeros(len(xyz), dtype=int)
    free = np.zeros_like(support)
    kernel = np.ones((7,7), np.uint8)
    h,w = frames.dtype['depth'].shape
    for frame, pose in zip(indices, poses):
        local = (xyz-pose[:3,3].astype('f4')) @ pose[:3,:3].astype('f4')
        z = local[:,2]
        idx = np.flatnonzero((z>.25)&(z<3.95)&(abs(local[:,0])<.52*z)&(abs(local[:,1])<.35*z))
        x,y,z = local[idx].T
        u = np.rint(K[0,0]*x/z+K[0,2]).astype(int)
        v = np.rint(K[1,1]*y/z+K[1,2]).astype(int)
        inside = (u>=4)&(u<w-4)&(v>=4)&(v<h-4)
        u,v,z,idx = u[inside],v[inside],z[inside],idx[inside]
        depth = frames[frame]['depth']
        support[idx] += abs(depth[v,u]*.001-z)<(.035+.006*z**2)
        nearest = cv2.erode(depth,kernel)[v,u]*.001
        free[idx] += (nearest<4)&(nearest>z+.10+.012*z**2)
    return (free<4)|(free<.8*support)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag_output',type=Path)
    parser.add_argument('result',type=Path)
    parser.add_argument('candidates',nargs='*',type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(2)
    root = args.bag_output
    cal = json.loads((root/'calibration.json').read_text())
    K = np.array(cal['K']).reshape(3,3)
    h,w = cal['height'],cal['width']
    dtype = np.dtype([('stamp','<f8'),('depth','<u2',(h,w)),('rgb','u1',(h,w,3))])
    frames = np.memmap(root/'frames.bin',dtype=dtype,mode='r')
    baseline = np.loadtxt(root/'ket_qua/ban_do_poses.txt')
    indices = np.searchsorted(frames['stamp'],baseline[:,0]-1e-5)
    assert np.allclose(frames['stamp'][indices],baseline[:,0],rtol=0,atol=1e-5)
    variants = {'original':baseline}
    for path in args.candidates:
        rows = np.loadtxt(path)
        if rows.shape != baseline.shape or not np.array_equal(rows[:,-1],baseline[:,-1]):
            raise ValueError(f'Incompatible keyframes in {path}')
        variants[path.stem] = rows
    poses = {k:camera_poses(rows,np.array(cal['T_link_color'])) for k,rows in variants.items()}
    metrics = check_pairs(frames,indices,K,poses)
    chosen = min(metrics,key=lambda k:metrics[k]['median_cm']+metrics[k]['p90_cm'])
    print(chosen,metrics,flush=True)
    result = fuse(frames,indices,K,poses[chosen])
    out = args.result
    (out/'ky_thuat').mkdir(exist_ok=True,parents=True)
    ply = np.empty(len(result),dtype=[('xyz','<f4',(3,)),('rgb','u1',(3,))])
    ply['xyz'] = result[:,:3]
    ply['rgb'] = result[:,3:].round()
    before = len(ply)
    ply = ply[reject_free_space(ply['xyz'].copy(), frames, indices, poses[chosen], K)]
    with (out/'ban_do_3d.ply').open('wb') as f:
        f.write(('ply\nformat binary_little_endian 1.0\nelement vertex '+str(len(ply))+
                 '\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n').encode())
        ply.tofile(f)
    (out/'ky_thuat'/'kiem_tra.json').write_text(json.dumps({'chosen':chosen,'metrics':metrics,'points':len(ply),'points_before_free_space_filter':before},indent=2))
    print('points',len(ply),flush=True)


if __name__ == '__main__':
    main()
