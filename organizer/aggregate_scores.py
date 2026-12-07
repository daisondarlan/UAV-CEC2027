#!/usr/bin/env python3
"""Aggregate trusted organizer-generated run summaries, never partial panels."""
import argparse
import csv
import itertools
import json
import math
from pathlib import Path

REF="6afe7fba59fe3939a0e30c8f1da9fb7d22a03fdf43eabc507b756b3cf50a7c98"
METRICS=("meanQuality","feasibleCheckpointRate","CAHV","endQuality")
INSTANCES=tuple(itertools.product(range(1,4),repeat=3))
BUDGET={1:115200,2:57600,3:23040}

def require(ok,message):
    if not ok:
        raise ValueError(message)

def aggregate(rows,algorithms,seeds,reference=REF):
    require(isinstance(algorithms,list) and algorithms and all(isinstance(a,str) and a.strip() for a in algorithms) and len(set(algorithms))==len(algorithms),"Invalid entrant list")
    require(isinstance(seeds,list) and seeds and all(type(s) is int and 0<=s<2**32 for s in seeds) and len(set(seeds))==len(seeds),"Invalid seed list")
    expected=set(itertools.product(algorithms,INSTANCES,seeds))
    found={}
    for row in rows:
        require(row["schema"]=="DYNUAV_CEC_RUN_SCORE_V1","Wrong score schema")
        require(row["referenceSHA256"]==reference,"Reference hash mismatch")
        instance=tuple(int(row[k]) for k in ("terrainID","severityID","frequencyID"))
        key=(row["algorithm"],instance,int(row["seed"]))
        require(key in expected,f"Unexpected run {key}")
        require(key not in found,f"Duplicate run {key}")
        fe=int(row["optimizationFE"]); offline=int(row["offlineScoringFE"])
        require(0<=fe<=BUDGET[instance[2]] and 0<=offline<=5760,f"Invalid FE count {key}")
        values={k:float(row[k]) for k in METRICS}
        require(all(math.isfinite(v) and v>=0 for v in values.values()),f"Invalid score {key}")
        require(all(values[k]<=1 for k in ("meanQuality","feasibleCheckpointRate","endQuality")),f"Score outside [0,1] {key}")
        require(values["meanQuality"]<=values["feasibleCheckpointRate"]+1e-12,f"Quality/feasibility mismatch {key}")
        found[key]=values
    missing=expected-found.keys()
    require(not missing,f"Incomplete panel: {len(missing)} missing runs; examples {sorted(missing)[:3]}")
    def avg(keys,k): return math.fsum(found[x][k] for x in keys)/len(keys)
    ranking=[]; per=[]
    for a in algorithms:
        keys=[(a,i,s) for i in INSTANCES for s in seeds]
        ranking.append(dict(algorithm=a,runs=len(keys),**{k:avg(keys,k) for k in METRICS}))
        for i in INSTANCES:
            keys=[(a,i,s) for s in seeds]
            per.append(dict(algorithm=a,terrainID=i[0],severityID=i[1],frequencyID=i[2],runs=len(keys),**{k:avg(keys,k) for k in METRICS}))
    ranking.sort(key=lambda x:(-x["meanQuality"],x["algorithm"]))
    last=None
    for i,row in enumerate(ranking,1):
        if row["meanQuality"]!=last: rank=i
        row["rank"]=rank
        last=row["meanQuality"]
    return ranking,per

def write(path,rows):
    with path.open("x",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config",type=Path,required=True,help="Organizer-approved JSON with algorithms and seeds")
    ap.add_argument("--scores",type=Path,nargs="+",required=True)
    ap.add_argument("--out",type=Path,required=True)
    args=ap.parse_args()
    cfg=json.loads(args.config.read_text())
    require(cfg.get("referenceSHA256")==REF,"Config reference hash mismatch")
    rows=[]
    for p in args.scores:
        with p.open(newline="") as f: rows.extend(csv.DictReader(f))
    ranking,per=aggregate(rows,cfg["algorithms"],cfg["seeds"])
    args.out.mkdir(parents=True,exist_ok=False)
    write(args.out/"ranking.csv",ranking); write(args.out/"instance_scores.csv",per)
    print(f"PASS complete panel: {len(rows)} runs, {len(ranking)} entrants")
if __name__=="__main__": main()
