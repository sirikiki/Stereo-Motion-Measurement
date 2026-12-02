"""Conservative one-plane completion for the RGB-D preview only."""
import cv2
import numpy as np


class TabletopPreview:
    stride = 3

    def __init__(self):
        self.geometry = None
        self.guide = None
        self.plane = None
        self.last_fit = 0
        self.fit_index = 0
        self.normal = None
        self.support_expires = None
        self.block_expires = None

    @staticmethod
    def fit(x, y, depth, rng):
        # For a pinhole camera, inverse depth is affine in normalized rays.
        points = np.column_stack((x, y, np.ones_like(x)))
        inverse = 1 / depth
        samples = rng.choice(len(depth), (48, 3))
        chooser = points[samples]
        regular = np.abs(np.linalg.det(chooser)) > .001
        if not regular.any():
            return None
        trials = np.linalg.solve(chooser[regular], inverse[samples[regular]][..., None])[..., 0].T
        horizontal = (trials[1]>0)&(trials[1]>=.63*np.linalg.norm(trials,axis=0))&(np.abs(trials[0])<.48*trials[1])
        trials = trials[:,horizontal]
        if not trials.size:
            return None
        residual = np.abs(points @ trials - inverse[:,None]) * depth[:,None]**2
        agree = residual < .012
        best = agree[:, np.argmax(agree.sum(axis=0))]
        if best.sum()<max(48,len(depth)*.23) or np.ptp(x[best])<.20 or np.ptp(y[best])<.10:
            return None
        return np.linalg.lstsq(points[best],inverse[best],rcond=None)[0]

    def propose(self, depth, color, K, ns):
        k = self.stride
        current = depth[::k,::k]
        color_small = cv2.GaussianBlur(np.ascontiguousarray(color[::k,::k]),(3,3),0)
        if self.geometry is None or self.geometry[0] != current.shape:
            yy,xx=np.indices(current.shape,dtype=np.float32)
            x=(xx*k-K[0,2])/K[0,0]
            y=(yy*k-K[1,2])/K[1,1]
            self.geometry=(current.shape,x,y,yy>=current.shape[0]*.60)
        _,x,y,lower=self.geometry
        valid=(current>=.15)&(current<=4)
        sampled=valid&lower
        moved=np.zeros(current.shape,np.uint8)
        if self.guide is not None:
            blue,green,red=cv2.split(cv2.absdiff(color_small,self.guide))
            delta=cv2.max(cv2.max(blue,green),red)
            moved=cv2.dilate(np.uint8(delta>20),np.ones((5,5),np.uint8))
        self.guide=color_small
        if ns-self.last_fit>220_000_000 or not self.last_fit:
            self.last_fit=ns
            self.fit_index+=1
            ys,xs=np.nonzero(sampled)
            if len(xs)<65:
                self.plane=None
            else:
                rng=np.random.default_rng(731+self.fit_index)
                keep=rng.choice(len(xs), min(len(xs),1100),replace=False)
                ys,xs=ys[keep],xs[keep]
                fit=self.fit(x[ys,xs],y[ys,xs],current[ys,xs],rng)
                if fit is not None and self.plane is not None and np.linalg.norm(fit-self.plane)<.18:
                    self.plane=.75*self.plane+.25*fit
                else:
                    self.plane=fit
                    self.support_expires=None
                self.normal=None if self.plane is None else self.plane / np.linalg.norm(self.plane)
        if self.plane is None:
            self.support_expires=None
            return None,None
        a,b,c=self.plane
        inv=a*x+b*y+c
        estimated=np.divide(1.,inv,out=np.zeros_like(inv),where=inv>.24)
        # Support must come from the current frame. A hull and a distance bound
        # prevent extrapolation outside the observed tabletop.
        supporting=sampled & (np.abs(current-estimated)<=.015) & (moved==0)
        if np.count_nonzero(supporting)<65:
            self.support_expires=None
            return None,None
        if self.support_expires is None:
            self.support_expires=np.zeros(current.shape,np.int64)
        # Merge recent measured supports to prevent the hull moving every time
        # scattered sensor matches disappear. Current contradictory depth or
        # color motion invalidates cached support immediately.
        self.support_expires[(moved!=0)|(valid&~supporting)]=0
        self.support_expires[supporting]=ns+570_000_000
        supporting=self.support_expires>ns
        ys,xs=np.nonzero(supporting)
        hull=np.zeros(current.shape,np.uint8)
        polygon=cv2.convexHull(np.column_stack((xs,ys)).astype(np.int32))
        cv2.fillConvexPoly(hull,polygon,1)
        distance,nearest=cv2.distanceTransformWithLabels(np.uint8(~supporting),cv2.DIST_L2,5,labelType=cv2.DIST_LABEL_PIXEL)
        lookup=np.zeros((int(nearest.max())+1,3),np.uint8)
        lookup[nearest[supporting]]=color_small[supporting]
        blue,green,red=cv2.split(cv2.absdiff(color_small,lookup[nearest]))
        color_agreement=cv2.max(cv2.max(blue,green),red)<=31
        closer=valid&(current+ .025<estimated)
        if self.block_expires is None:
            self.block_expires=np.zeros(current.shape,np.int64)
        self.block_expires[(moved!=0)|closer]=ns+450_000_000
        exclusion=cv2.dilate(np.uint8(self.block_expires>ns),np.ones((7,7),np.uint8))
        mask=lower&(hull!=0)&(distance<=12)&color_agreement&(exclusion==0)&(estimated>=.15)
        size=(depth.shape[1],depth.shape[0])
        candidate=cv2.resize(estimated,((estimated.shape[1]-1)*k+1,(estimated.shape[0]-1)*k+1),interpolation=cv2.INTER_LINEAR)
        candidate=cv2.copyMakeBorder(candidate,0,size[1]-candidate.shape[0],0,size[0]-candidate.shape[1],
                                    cv2.BORDER_REPLICATE)
        allowed=cv2.resize(np.uint8(mask),size,interpolation=cv2.INTER_NEAREST).astype(bool)
        return candidate,allowed
