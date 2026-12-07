#!/usr/bin/env python3
"""Rank complete trusted organizer-generated static score panels."""
import argparse
import csv
import itertools
import json
import math
from pathlib import Path

REF="c569a37c46b4ca1bde95498cb096ac20587c233818420debf970784146080e55"
INSTANCES=tuple(range(1,15))
METRICS=("score","tightHVScore","boundedIGDPlusScore")

def require(ok,message):
    if not ok:
        raise ValueError(message)

def integer(x):
    # CSV integers are decimal strings; do not truncate non-integer floats.
    require(type(x) is int or (isinstance(x,str) and x.isascii() and x.isdecimal()),f"Invalid integer: {x!r}")
    return int(x)

def aggregate(rows,algorithms,seeds,reference=REF):
    require(isinstance(algorithms,list) and algorithms and all(isinstance(a,str) and a.strip() for a in algorithms) and len(set(algorithms))==len(algorithms),"Invalid entrant list")
    require(isinstance(seeds,list) and seeds and all(type(s) is int and 0<=s<2**32 for s in seeds) and len(set(seeds))==len(seeds),"Invalid seed list")
    expected=set(itertools.product(algorithms,INSTANCES,seeds))
    found={}
    for row in rows:
        require(row["schema"]=="STATICUAV_CEC_RUN_SCORE_V1","Wrong score schema")
        require(row["referenceSHA256"]==reference,"Reference hash mismatch")
        key=(row["algorithm"],integer(row["instanceID"]),integer(row["seed"]))
        require(key in expected,f"Unexpected run {key}")
        require(key not in found,f"Duplicate run {key}")
        require(integer(row["optimizationFE"])==10000,f"Incomplete budget {key}")
        n=integer(row["reportedCount"]); offline=integer(row["offlineScoringFE"])
        f=integer(row["feasibleCount"]); nd=integer(row["nondominatedCount"])
        require(0<=nd<=f<=n<=96 and offline==n and ((nd==0)==(f==0)),f"Invalid report counts {key}")
        values={k:float(row[k]) for k in METRICS}
        require(all(math.isfinite(v) and v>=0 for v in values.values()),f"Invalid scores {key}")
        require(values["boundedIGDPlusScore"]<=1,f"IGD+ score outside [0,1] {key}")
        require((f>0 and values["boundedIGDPlusScore"]>0) or (f==0 and all(v==0 for v in values.values())),f"Feasibility/score mismatch {key}")
        elapsed=float(row["wallSeconds"])
        require(math.isfinite(elapsed) and elapsed>=0,f"Invalid runtime {key}")
        found[key]=dict(values,feasibleRun=float(f>0))
    missing=expected-found.keys()
    require(not missing,f"Incomplete panel: {len(missing)} missing runs; examples {sorted(missing)[:3]}")
    def avg(keys,k):
        return math.fsum(found[x][k] for x in keys)/len(keys)
    def summary(keys):
        return dict(runs=len(keys),**{k:avg(keys,k) for k in METRICS},feasibleRunRate=avg(keys,"feasibleRun"))
    ranking=[]; per=[]
    for a in algorithms:
        ranking.append(dict(algorithm=a,**summary([(a,i,s) for i in INSTANCES for s in seeds])))
        for i in INSTANCES:
            per.append(dict(algorithm=a,instanceID=i,**summary([(a,i,s) for s in seeds])))
    ranking.sort(key=lambda x:(-x["score"],x["algorithm"]))
    last=None
    for i,row in enumerate(ranking,1):
        if row["score"]!=last: rank=i
        row["rank"]=rank
        last=row["score"]
    return ranking,per

def write(path,rows):
    with path.open("x",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config",type=Path,required=True)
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
    print(f"PASS complete static panel: {len(rows)} runs, {len(ranking)} entrants")
if __name__=="__main__": main()
