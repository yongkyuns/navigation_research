"""Causal finite-route profile registration of an observed navigation history."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import heapq
import math

import numpy as np

WINDOW_M = 40.
WINDOW_S = 8.
SAMPLE_SPACING_M = 3.
MIN_SPAN_M = 9.
MAX_GAP_S = 2.
STATION_SEARCH_M = 20.
LOOKAHEAD_M = 20.
MAX_BRANCHES = 8
HUBER_M = 2.
RIDGE = 0.01
MAX_SHIFT_M = 40.
MAX_BACKTRACK_M = 2.
STATION_MARGIN_M = 5.
MIN_SUPPORT = 0.7
AMBIGUITY_COST_M2 = 0.25
AMBIGUITY_SHIFT_M = 1.


@dataclass
class Edge:
    identity: str
    points: np.ndarray
    successors: list[str]

    def __post_init__(self):
        delta=np.diff(self.points,axis=0)
        self.lengths=np.linalg.norm(delta,axis=1)
        self.tangents=delta/self.lengths[:,None]
        self.stations=np.concatenate(([0.],np.cumsum(self.lengths)))
        self.length=float(self.stations[-1])

    def station(self, point):
        along=np.einsum("ij,ij->i",point-self.points[:-1],self.tangents)
        along=np.clip(along,0.,self.lengths)
        nearest=self.points[:-1]+along[:,None]*self.tangents
        i=int(np.argmin(np.sum((nearest-point)**2,axis=1)))
        return float(self.stations[i]+along[i])


@dataclass(frozen=True)
class Observation:
    epoch: float
    travel: float
    position: np.ndarray
    station: float
    tangent: np.ndarray
    residual: float


@dataclass(frozen=True)
class Occurrence:
    edge: Edge
    start: float


@dataclass
class RouteLegs:
    starts: np.ndarray
    tangents: np.ndarray
    lengths: np.ndarray
    stations: np.ndarray

    @classmethod
    def build(cls, path, lower, upper):
        starts,tangents,lengths,stations=[],[],[],[]
        for occurrence in path:
            edge=occurrence.edge
            station=edge.stations[:-1]+occurrence.start
            mask=(station+edge.lengths>=lower)&(station<=upper)
            starts.extend(edge.points[:-1][mask])
            tangents.extend(edge.tangents[mask])
            lengths.extend(edge.lengths[mask])
            stations.extend(station[mask])
        return cls(np.asarray(starts),np.asarray(tangents),np.asarray(lengths),np.asarray(stations))


class Graph:
    def __init__(self, graph):
        self.edges={e["id"]:Edge(e["id"],np.asarray(e["points_enu_m"]),e["successors"])
                    for e in graph["edges"]}

    def connect(self, old, old_station, new, new_station, bound):
        """Shortest feasible directed path excluding the previous edge."""
        if old==new:
            return [] if -STATION_MARGIN_M<=new_station-old_station<=bound else None
        remaining=self.edges[old].length-old_station
        queue=[(remaining,old,())]
        visited={old:remaining}
        while queue:
            distance,edge_id,path=heapq.heappop(queue)
            if distance>visited[edge_id]:
                continue
            for successor in self.edges[edge_id].successors:
                if successor==new:
                    if distance+new_station<=bound:
                        return [*path,new]
                    continue
                end=distance+self.edges[successor].length
                if end<=bound and end<visited.get(successor,math.inf):
                    visited[successor]=end
                    heapq.heappush(queue,(end,successor,(*path,successor)))
        return None

    def extensions(self, edge_id, remaining):
        """Enumerate connected upcoming continuations within the lookahead."""
        def visit(identity, distance, path):
            if len(result)>MAX_BRANCHES:
                return
            successors=self.edges[identity].successors
            if distance<=0 or not successors:
                result.append(path)
                return
            for successor in successors:
                edge=self.edges[successor]
                visit(successor,distance-edge.length,(*path,successor))
        result=[]
        visit(edge_id,remaining,())
        return result if len(result)<=MAX_BRANCHES else None


def huber(distance):
    return np.where(distance<=HUBER_M,0.5*distance**2,HUBER_M*(distance-0.5*HUBER_M))


def initial_shift(observations):
    normals=np.asarray([[-o.tangent[1],o.tangent[0]] for o in observations])
    residual=np.asarray([o.residual for o in observations])
    # Equal spatially selected samples. The normalized objective deliberately
    # avoids interpreting the number of correlated points as independent evidence.
    shift=np.zeros(2)
    for _ in range(3):
        r=residual+normals@shift
        weight=np.minimum(1.,HUBER_M/np.maximum(np.abs(r),1e-12))/len(observations)
        matrix=normals.T@(weight[:,None]*normals)+RIDGE*np.eye(2)
        shift=np.linalg.solve(matrix,-normals.T@(weight*residual))
    return shift


def ordered_assignment(cost,stations,travel):
    # Dynamic programming over finite candidate projections, with each
    # transition constrained by directed station order and traveled distance.
    objective=huber(np.sqrt(cost[0]))
    predecessors=[]
    for i in range(1,len(cost)):
        progression=stations[i][None,:]-stations[i-1][:,None]
        feasible=(progression>=-MAX_BACKTRACK_M)&(progression<=travel[i]-travel[i-1]+STATION_MARGIN_M)
        candidates=np.where(feasible,objective[:,None],np.inf)
        previous=np.argmin(candidates,axis=0)
        objective=candidates[previous,np.arange(len(previous))]+huber(np.sqrt(cost[i]))
        predecessors.append(previous)
    end=int(np.argmin(objective))
    if not math.isfinite(float(objective[end])):
        return None
    indices=[end]
    for previous in reversed(predecessors):
        indices.append(int(previous[indices[-1]]))
    return np.asarray(indices[::-1])


def correspondences(legs, points, reference, travel, shift):
    """Closest finite projections restricted to an ordered local station band."""
    lower=np.maximum(0.,reference[:,None]-STATION_SEARCH_M-legs.stations[None,:])
    upper=np.minimum(legs.lengths[None,:],reference[:,None]+STATION_SEARCH_M-legs.stations[None,:])
    valid=lower<=upper
    diff=points[:,None,:]+shift-legs.starts[None,:,:]
    along=np.einsum("ijk,jk->ij",diff,legs.tangents)
    clipped=np.maximum(lower,np.minimum(along,upper))
    error=diff-clipped[:,:,None]*legs.tangents[None,:,:]
    cost=np.einsum("ijk,ijk->ij",error,error)
    cost=np.where(valid,cost,np.inf)
    idx=np.argmin(cost,axis=1)
    k=np.arange(len(points))
    if not np.all(np.isfinite(cost[k,idx])):
        return None
    station=legs.stations[idx]+clipped[k,idx]
    progression=np.diff(station)
    if np.any(progression < -MAX_BACKTRACK_M) or np.any(progression > np.diff(travel)+STATION_MARGIN_M):
        # A greedy nearest point can violate route ordering near a corner even
        # when an equally plausible adjacent segment supports the path. Solve
        # the small ordered station assignment rather than invent a jump.
        stations=legs.stations[None,:]+clipped
        indexed=ordered_assignment(cost,stations,travel)
        if indexed is None:
            return None
        idx=indexed
        station=stations[k,idx]
    # Endpoint-only correspondence participates in the finite-profile score.
    # It provides no fabricated longitudinal or infinite-line restraint.
    interior=(along[k,idx]>=lower[k,idx]-1e-8)&(along[k,idx]<=upper[k,idx]+1e-8)
    if np.count_nonzero(interior)<max(3,math.ceil(MIN_SUPPORT*len(points))):
        return None
    tangent=legs.tangents[idx]
    normals=np.column_stack((-tangent[:,1],tangent[:,0]))
    residual=np.einsum("ij,ij->i",points-legs.starts[idx],normals)
    return normals,residual,interior,np.sqrt(cost[k,idx]),station


def fit_route(legs, points, reference, travel, seed, direction=None):
    shift=seed.copy() if direction is None else direction*np.dot(direction,seed)
    best=None
    count=len(points)
    for _ in range(6):
        matched=correspondences(legs,points,reference,travel,shift)
        if matched is None:
            break
        normals,residual,interior,distance,station=matched
        if np.linalg.norm(shift)>MAX_SHIFT_M:
            break
        objective=float(np.mean(huber(distance))+0.5*RIDGE*np.dot(shift,shift))
        weight=interior*np.minimum(1.,HUBER_M/np.maximum(distance,1e-12))/count
        information=normals.T@(weight[:,None]*normals)
        if best is None or objective<best["cost"]:
            eig=np.linalg.eigvalsh(information)
            best={"shift":shift.copy(),"cost":objective,"fit_rms":float(np.sqrt(np.mean(distance**2))),
                  "normal_rank_ratio":float(max(0.,eig[0])/max(eig[-1],1e-12)),
                  "finite_support":int(np.count_nonzero(interior)),
                  "current_station":float(station[-1]),"last_matched_station":float(np.max(station))}
        rhs=-normals.T@(weight*residual)
        if direction is None:
            update=np.linalg.solve(information+RIDGE*np.eye(2),rhs)
        else:
            update=direction*(np.dot(direction,rhs)/(direction@information@direction+RIDGE))
        if np.linalg.norm(update-shift)<0.001:
            break
        shift=update
    return best


class Registration:
    def __init__(self,graph):
        self.graph=graph
        self.route=[]
        self.history=deque()
        self.travel=0.
        self.previous_row=None
        self.last_support=None

    def reset(self, edge):
        self.route=[Occurrence(edge,0.)]
        self.history.clear()

    def estimate(self,row):
        epoch=row["epoch_s"]
        if self.previous_row is not None:
            prev=self.previous_row
            dt=epoch-prev["epoch_s"]
            if dt<=0:
                raise ValueError("Nonincreasing physical epoch")
            self.travel+=0.5*dt*(prev["speed_mps"]+row["speed_mps"])
        self.previous_row=row
        if not row["admitted"]:
            return {"status":"No admitted road"}
        if row["speed_mps"]<2.:
            return {"status":"Low speed"}
        edge=self.graph.edges[row["raw_edge_id"]]
        position=np.asarray(row["position_en_m"])
        station=edge.station(np.asarray(row["projection_en_m"]))
        connected=False
        if self.last_support is not None:
            prev,old_station=self.last_support
            dt=epoch-prev["epoch_s"]
            if dt<=MAX_GAP_S:
                speed=max(row["speed_mps"],prev["speed_mps"])
                bound=(speed+3.)*dt+2.*dt**2+STATION_MARGIN_M
                path=self.graph.connect(prev["raw_edge_id"],old_station,edge.identity,station,bound)
                if path is not None:
                    for identity in path:
                        previous=self.route[-1]
                        self.route.append(Occurrence(self.graph.edges[identity],
                                                     previous.start+previous.edge.length))
                    connected=True
        if not connected:
            self.reset(edge)
        self.last_support=(row,station)
        current=Observation(epoch,self.travel,position,self.route[-1].start+station,
                            np.asarray(row["tangent_en"]),row["residual_m"])
        self.history.append(current)
        while len(self.history)>1 and (epoch-self.history[0].epoch>WINDOW_S
                                       or self.travel-self.history[0].travel>WINDOW_M):
            self.history.popleft()
        # Select samples by physical travel, not the number of 10 Hz epochs.
        selected=[current]
        for old in reversed(self.history):
            if selected[-1].travel-old.travel>=SAMPLE_SPACING_M:
                selected.append(old)
        selected.reverse()
        span=selected[-1].travel-selected[0].travel
        if len(selected)<4 or span<MIN_SPAN_M:
            return {"status":"Insufficient history","history_span_m":span}
        first=selected[0].station
        while len(self.route)>1 and self.route[0].start+self.route[0].edge.length<first-STATION_SEARCH_M:
            self.route.pop(0)
        final=self.route[-1]
        remaining=LOOKAHEAD_M-(final.start+final.edge.length-current.station)
        extensions=self.graph.extensions(edge.identity,remaining)
        if extensions is None:
            return {"status":"Too many upcoming branches","history_span_m":span}
        points=np.asarray([o.position for o in selected])
        reference=np.asarray([o.station for o in selected])
        travel=np.asarray([o.travel for o in selected])
        seed=initial_shift(selected)
        current_normal=np.array([-current.tangent[1],current.tangent[0]])
        segment_shift=-current.residual*current_normal
        seeds=[seed]
        if np.linalg.norm(seed-segment_shift)>1.:
            seeds.append(segment_shift)
        fits,lateral_fits=[],[]
        lateral_seed=current_normal*np.dot(current_normal,seed)
        lateral_seeds=[lateral_seed]
        if np.linalg.norm(lateral_seed-segment_shift)>1.:
            lateral_seeds.append(segment_shift)
        for extension in extensions:
            path=list(self.route)
            for identity in extension:
                previous=path[-1]
                path.append(Occurrence(self.graph.edges[identity],previous.start+previous.edge.length))
            legs=RouteLegs.build(path,float(reference.min()-STATION_SEARCH_M),
                                 float(reference.max()+STATION_SEARCH_M))
            for guesses,direction,collection in ((seeds,None,fits),(lateral_seeds,current_normal,lateral_fits)):
                candidates=[fit_route(legs,points,reference,travel,guess,direction) for guess in guesses]
                best=min((f for f in candidates if f is not None),key=lambda f:f["cost"],default=None)
                if best is not None:
                    best["extension"]=list(extension)
                    collection.append(best)
        def select(collection):
            if not collection:
                return None,"Unsupported profile fit"
            collection.sort(key=lambda f:f["cost"])
            best=collection[0]
            for other in collection[1:]:
                difference=abs(np.dot(current_normal,other["shift"]-best["shift"]))
                if other["cost"]-best["cost"]<=AMBIGUITY_COST_M2 and difference>AMBIGUITY_SHIFT_M:
                    return None,"Ambiguous upcoming branches"
            return best,"Registered"
        full,full_status=select(fits)
        lateral,status=select(lateral_fits)
        result={"status":status,"full_status":full_status,"history_span_m":span,
                "history_points":len(selected),"branches":len(extensions),
                "segment_en_m":segment_shift.tolist()}
        if full is not None:
            shift=full["shift"]
            result.update(profile_translation_en_m=shift.tolist(),
                          profile_projected_en_m=(current_normal*np.dot(current_normal,shift)).tolist(),
                          full_fit_rms=full["fit_rms"],full_rank_ratio=full["normal_rank_ratio"],
                          full_lookahead_used=full["last_matched_station"]>final.start+final.edge.length+1e-6)
        if lateral is not None:
            history_only=None
            if any(extensions):
                past_legs=RouteLegs.build(self.route,float(reference.min()-STATION_SEARCH_M),
                                          float(reference.max()+STATION_SEARCH_M))
                past_fits=[fit_route(past_legs,points,reference,travel,guess,current_normal) for guess in lateral_seeds]
                past_best=min((f for f in past_fits if f is not None),key=lambda f:f["cost"],default=None)
                if past_best is not None:
                    history_only=past_best["shift"].tolist()
            result.update(profile_lateral_en_m=lateral["shift"].tolist(),
                          lookahead_used=lateral["last_matched_station"]>final.start+final.edge.length+1e-6,
                          history_only_lateral_en_m=history_only,
                          supported_branches=len(lateral_fits),
                          **{k:v for k,v in lateral.items() if k!="shift"})
        return result
