import unittest
import cv2
import numpy as np
from lane_geometry import LaneGeometry


class LaneGeometryTest(unittest.TestCase):
    def frame(self,left=True,right=True,shift=0,dashed=True):
        h,w=360,640
        image=np.zeros((h,w),np.uint8)
        for y in range(185,350):
            if dashed and (y//17)%3==1:
                continue
            yy=y/h
            half=(.23+(yy-.65)*(.48-.23)/.23)*w*.5
            center=w/2+shift+50*(yy-.7)**2
            if left:
                cv2.circle(image,(round(center-half),y),2,255,-1)
            if right:
                cv2.circle(image,(round(center+half),y),2,255,-1)
        return image

    def test_dashed_curved_pair(self):
        m=self.frame(shift=24)
        fit=LaneGeometry().fit(m)
        self.assertEqual(fit.observed_sides,2)
        np.testing.assert_allclose(fit.center,[344,346],atol=7)

    def test_unseen_side_is_not_filled(self):
        g=LaneGeometry()
        g.fit(self.frame())
        fit=g.fit(self.frame(right=False))
        self.assertEqual(fit.observed_sides,1)
        self.assertIsNone(fit.right)
        np.testing.assert_allclose(fit.center,[320,322],atol=8)

    def test_empty_or_road_unsupported_stops_without_stale(self):
        g=LaneGeometry()
        m=self.frame()
        self.assertIsNotNone(g.fit(m).center)
        self.assertIsNone(g.fit(np.zeros_like(m)).center)
        self.assertIsNone(g.fit(m,np.zeros_like(m)).center)

    def test_broad_blobs_are_not_lines(self):
        m=np.zeros((360,640),np.uint8)
        m[195:350,40:220]=255
        self.assertIsNone(LaneGeometry().fit(m).center)


if __name__=="__main__":
    unittest.main()
