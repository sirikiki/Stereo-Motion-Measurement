"""Current-image support tracking with bounded, quality-approved view templates."""
import cv2
import numpy as np


class RegionTracker:
    def __init__(self,rgb,mask):
        self.sift=cv2.SIFT_create(nfeatures=1400);self.templates=[];self.last_learn=0;self.frames=0
        self._template(rgb,mask);self.previous=None;self.previous_mask=None;self.previous_features=None;self.method='missing';self.inliers=0

    def _template(self,rgb,mask):
        gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY);mask=(mask>0).astype('uint8')*255
        feature_mask=cv2.erode(mask,np.ones((3,3),np.uint8))
        kp,des=self.sift.detectAndCompute(gray,feature_mask)
        if des is not None and len(kp)>=8:
            self.templates.append((kp,des,mask))
            if len(self.templates)>6:self.templates.pop(1)  # Preserve the explicit initial user selection.

    def reset(self):self.previous=self.previous_mask=self.previous_features=None

    def warp(self,source,src,dst,shape):
        if len(src)<8:return None
        src=np.float32(src).reshape(-1,2);dst=np.float32(dst).reshape(-1,2)
        finite=np.isfinite(src).all(axis=1)&np.isfinite(dst).all(axis=1);src,dst=src[finite],dst[finite]
        if len(src)<8:return None
        H,good=cv2.findHomography(src,dst,cv2.RANSAC,2.5)
        if H is None or good is None or good.sum()<8 or good.mean()<.55 or not np.isfinite(H).all():return None
        inside=src[good.ravel()>0]
        if cv2.contourArea(cv2.convexHull(inside))<max(16,.04*np.count_nonzero(source)):return None
        ys,xs=np.where(source>0);corners=np.float32([[xs.min(),ys.min()],[xs.max(),ys.min()],[xs.max(),ys.max()],[xs.min(),ys.max()]])
        mapped=cv2.perspectiveTransform(corners[None],H)[0]
        if not np.isfinite(mapped).all() or not cv2.isContourConvex(mapped):return None
        area_ratio=cv2.contourArea(mapped)/max(1,cv2.contourArea(corners))
        if not .35<area_ratio<2.8:return None
        mask=cv2.warpPerspective(source,H,shape[::-1],flags=cv2.INTER_NEAREST)
        if not 256<=np.count_nonzero(mask)<=.85*mask.size:return None
        self.inliers=int(good.sum());return mask

    def locate(self,rgb):
        gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY);mask=None;self.method='missing';self.inliers=0;self.frames+=1
        if self.previous is not None:
            p=cv2.goodFeaturesToTrack(self.previous,220,.01,5,mask=self.previous_features)
            if p is not None and len(p)>=8:
                q,ok,_=cv2.calcOpticalFlowPyrLK(self.previous,gray,p,None)
                if q is not None:
                    back,ok2,_=cv2.calcOpticalFlowPyrLK(gray,self.previous,q,None)
                    if back is not None:
                        good=(ok.ravel()>0)&(ok2.ravel()>0)&(np.linalg.norm(back-p,axis=2).ravel()<1.)
                        # Forward/backward agreement alone can follow an unrelated occluder.
                        for i in np.flatnonzero(good):
                            a=cv2.getRectSubPix(self.previous,(9,9),tuple(p[i,0])).astype(float)
                            b=cv2.getRectSubPix(gray,(9,9),tuple(q[i,0])).astype(float)
                            a-=a.mean();b-=b.mean();n=np.linalg.norm(a)*np.linalg.norm(b)
                            good[i]=n>1 and (a*b).sum()/n>.6
                        mask=self.warp(self.previous_mask,p[good],q[good],gray.shape)
                        if mask is not None:self.method='observed_flow'
        if mask is None and self.templates:
            kp,des=self.sift.detectAndCompute(gray,None)
            if des is not None and len(des)>=2:
                matcher=cv2.BFMatcher()
                for tk,td,tm in reversed(self.templates):
                    reverse={m.queryIdx:m.trainIdx for m in matcher.match(des,td)}
                    pairs=matcher.knnMatch(td,des,k=2)
                    good=[a for pair in pairs if len(pair)==2 for a,b in [pair] if a.distance<.72*b.distance and reverse.get(a.trainIdx)==a.queryIdx]
                    mask=self.warp(tm,[tk[m.queryIdx].pt for m in good],[kp[m.trainIdx].pt for m in good],gray.shape)
                    if mask is not None:self.method='template_sift';break
        if mask is None:self.reset()
        return mask

    def observe(self,rgb,mask,features=None):
        self.previous=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
        self.previous_mask=(mask>0).astype('uint8')*255
        self.previous_features=self.previous_mask if features is None else features

    def accept(self,rgb,rendered_mask,observed=None,learn=False):
        support=(rendered_mask>0)&((observed>0) if observed is not None else True)
        self.observe(rgb,rendered_mask,cv2.erode(support.astype('uint8')*255,np.ones((3,3),np.uint8)))
        if learn and self.frames-self.last_learn>=8:
            self._template(rgb,rendered_mask);self.last_learn=self.frames


def box_points(bounds,pose,projection):
    low,high=np.asarray(bounds)
    vertices=np.array([[x,y,z,1.] for x in (low[0],high[0]) for y in (low[1],high[1]) for z in (low[2],high[2])])
    camera=(np.asarray(pose)@vertices.T).T;uvw=(np.asarray(projection)@camera.T).T
    if np.any(uvw[:,2]<=0) or not np.isfinite(uvw).all():return None
    return uvw[:,:2]/uvw[:,2,None]


BOX_EDGES=[(i,j) for i in range(8) for j in range(i+1,8) if (i^j) in (1,2,4)]
