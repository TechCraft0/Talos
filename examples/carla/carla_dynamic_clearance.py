"""Measurement-only dynamic participant telemetry in the ego frame."""
import math
import cv2
import numpy as np


def footprint(actor, transform):
    xy=np.array([(p.x,p.y) for p in actor.bounding_box.get_world_vertices(transform)],np.float32)
    return cv2.convexHull(xy).reshape(-1,2)


def point_edges(points, polygon):
    ends=np.roll(polygon,-1,axis=0)
    direction=ends-polygon
    norm=np.maximum((direction**2).sum(axis=1),1e-9)
    offset=points[:,None,:]-polygon[None,:,:]
    scale=np.clip((offset*direction).sum(axis=2)/norm,0,1)
    return float(np.sqrt(((offset-scale[...,None]*direction)**2).sum(axis=2)).min())


def clearance(a,b):
    if len(a)<3 or len(b)<3:
        return None
    overlap,_=cv2.intersectConvexConvex(a,b)
    return 0. if overlap>0 else min(point_edges(a,b),point_edges(b,a))


def actor_samples(snapshot,ego,actors):
    state=snapshot.find(ego.id)
    if state is None:
        return []
    transform=state.get_transform()
    base=footprint(ego,transform)
    yaw=math.radians(transform.rotation.yaw)
    c,s=math.cos(yaw),math.sin(yaw)
    rows=[]
    for role,actor in actors.items():
        state=snapshot.find(actor.id)
        if state is None:
            continue
        target=state.get_transform()
        delta=target.location-transform.location
        d=math.hypot(delta.x,delta.y)
        if d>55:
            continue
        rows.append(dict(role=role,id=actor.id,x=c*delta.x+s*delta.y,y=-s*delta.x+c*delta.y,
                         speed=state.get_velocity().length(),center_distance_m=d,
                         clearance_m=clearance(base,footprint(actor,target))))
    return rows
