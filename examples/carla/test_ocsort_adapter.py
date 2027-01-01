import unittest
from types import SimpleNamespace
from ocsort_adapter import MetricOcSort


def hit(label,shift=0.,metric=True):
    return SimpleNamespace(label=label,bbox_xywh=(100+shift,70,35,38),confidence=.9,
                           x=10. if metric else None,y=0. if metric else None)


class OcSortTests(unittest.TestCase):
    def test_same_pixel_distinct_classes_keep_ids(self):
        s=MetricOcSort(640,360)
        first=s.update(0,[hit(i) for i in (0,1,2)])
        later=s.update(.05,[hit(i,2) for i in (0,1,2)])
        self.assertEqual(len({t.id for t in first}),3)
        self.assertEqual([(t.id,t.label) for t in first],[(t.id,t.label) for t in later])

    def test_occlusion_and_unmatched_depth(self):
        s=MetricOcSort(640,360)
        old,=s.update(0,[hit(0)])
        self.assertEqual(s.update(.05,[]),())
        self.assertEqual(s.update(.1,[hit(0,1,False)]),())
        again,=s.update(.15,[hit(0,2)])
        self.assertEqual(old.id,again.id)

    def test_late_class_does_not_reset_an_active_id_allocator(self):
        s=MetricOcSort(640,360)
        initial,=s.update(0,[hit(2)])
        s.update(.05,[hit(2),hit(0,70)])
        tracks=s.update(.10,[hit(2),hit(2,180),hit(0,70)])
        self.assertGreaterEqual(len(tracks),2)
        self.assertEqual(len({t.id for t in tracks}),len(tracks))
        self.assertIn(initial.id,{t.id for t in tracks})
