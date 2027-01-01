"""Simulator truth evaluator. Call after control; outputs never enter planning."""
from collections import Counter, defaultdict
import numpy as np


def boxes_for_snapshot(snapshot, actors):
    boxes = {}
    for role, actor in actors.items():
        state = snapshot.find(actor.id)
        if state is None:
            continue
        verts = actor.bounding_box.get_world_vertices(state.get_transform())
        boxes[role] = np.asarray([(p.x,p.y,p.z,1.) for p in verts])
    return boxes


class MixedEvaluator:
    def __init__(self, width, height, focal):
        self.width,self.height,self.focal = width,height,focal
        self.counts = defaultdict(Counter)
        self.ids = defaultdict(Counter)
        self.last_id = {}
        self.longest = Counter()
        self.run = Counter()

    def update(self, view, truth, objects, tracks):
        matrix = np.asarray(view.get_inverse_matrix(),float)
        for role, category in [('crossing_pedestrian',0),('cyclist',1)]:
            if role not in truth:
                continue
            local = (truth[role] @ matrix.T)[:, :3]
            if local[:,0].min() < .5:
                continue
            uv=np.column_stack((self.width/2+self.focal*local[:,1]/local[:,0],
                                self.height/2-self.focal*local[:,2]/local[:,0]))
            lo=np.maximum(np.min(uv,axis=0),0.)
            hi=np.minimum(np.max(uv,axis=0),(self.width-1,self.height-1))
            if min(hi-lo) < 8:
                self.run[role]=0
                continue
            count=self.counts[role]
            count["in_image_frames"]+=1
            count["detectable_bbox_only"]+=1
            matched=[]
            for item in objects:
                if item.label != category:
                    continue
                x,y,w,h=item.bbox_xywh
                start,end=np.array([x,y]),np.array([x+w,y+h])
                intersection=np.maximum(0.,np.minimum(end,hi)-np.maximum(start,lo)).prod()
                union=w*h+(hi-lo).prod()-intersection
                if union>0 and intersection/union >= .20:
                    matched.append((intersection/union,item))
            if not matched:
                self.run[role]=0
                continue
            count["detected_frames"]+=1
            best=max(matched,key=lambda pair:pair[0])[1]
            if best.x is None or best.y is None:
                self.run[role]=0
                continue
            count["fused_frames"]+=1
            choices=[t for t in tracks if t.label==category]
            match=min(choices,key=lambda t:(t.x-best.x)**2+(t.y-best.y)**2,default=None)
            if match is None or (match.x-best.x)**2+(match.y-best.y)**2 > 1.0:
                self.run[role]=0
                continue
            count["tracked_frames"]+=1
            previous=self.last_id.get(role)
            if previous is not None and previous != match.id:
                count["id_changes"]+=1
                self.run[role]=0
            self.last_id[role]=match.id
            self.ids[role][match.id]+=1
            self.run[role]+=1
            self.longest[role]=max(self.run[role],self.longest[role])

    def report(self):
        return {role:dict(self.counts[role],track_ids=dict(self.ids[role]),longest_track_run=self.longest[role])
                for role in ("crossing_pedestrian","cyclist")}
