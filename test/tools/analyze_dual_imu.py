"""Analyze an immutable triple-IMU raw CSV and write a sibling JSON report."""
import argparse, csv, json, math
from pathlib import Path
import numpy as np
from dual_imu_schema import COUNTER_COLUMNS, COUNTER_START, CSV_HEADER, FLOAT_COUNT

def metric_summary(values):
    v=np.asarray(values,dtype=float)
    if v.size==0:return {"p50":None,"p95":None,"max":None}
    return {"p50":float(np.percentile(v,50)),"p95":float(np.percentile(v,95)),"max":float(np.max(v))}

def _normalize_quaternions(q):
    a=np.asarray(q,dtype=float)
    if a.ndim!=2 or a.shape[1]!=4:raise ValueError("quaternions must have shape (N, 4)")
    n=np.linalg.norm(a,axis=1)
    if np.any(n<=0) or np.any(~np.isfinite(n)):raise ValueError("quaternions must be finite and non-zero")
    return a/n[:,None]

def _quaternion_multiply(l,r):
    lw,lx,ly,lz=np.moveaxis(l,-1,0);rw,rx,ry,rz=np.moveaxis(r,-1,0)
    return np.stack([lw*rw-lx*rx-ly*ry-lz*rz,lw*rx+lx*rw+ly*rz-lz*ry,
                     lw*ry-lx*rz+ly*rw+lz*rx,lw*rz+lx*ry-ly*rx+lz*rw],axis=-1)

def _euler_degrees(q):
    q=_normalize_quaternions(q);w,x,y,z=np.moveaxis(q,-1,0)
    return np.degrees(np.stack([np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y)),
      np.arcsin(np.clip(2*(w*y-z*x),-1,1)),np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))],axis=1))

def _wrap_degrees(v):return (np.asarray(v)+180.0)%360.0-180.0

def attitude_error_series(estimated,reference,align_initial_yaw=False):
    e=_normalize_quaternions(estimated);r=_normalize_quaternions(reference)
    if e.shape!=r.shape or len(e)==0:raise ValueError("quaternion sequences must have the same non-zero length")
    if align_initial_yaw:
        angle=math.radians(float(_euler_degrees(r[:1])[0,2]-_euler_degrees(e[:1])[0,2]))/2
        align=np.tile([math.cos(angle),0,0,math.sin(angle)],(len(e),1));e=_normalize_quaternions(_quaternion_multiply(align,e))
    dot=np.clip(np.abs(np.sum(e*r,axis=1)),0,1)
    return np.degrees(2*np.arccos(dot)),np.abs(_wrap_degrees(_euler_degrees(e)-_euler_degrees(r)))

def attitude_error_metrics(estimated,reference,align_initial_yaw=False):
    q,e=attitude_error_series(estimated,reference,align_initial_yaw)
    return {"quaternion_deg":metric_summary(q),"roll_deg":metric_summary(e[:,0]),
      "pitch_deg":metric_summary(e[:,1]),"yaw_deg":metric_summary(e[:,2]),
      "yaw_basis":"initial-yaw gauge aligned; not absolute yaw" if align_initial_yaw else "unaligned relative comparison; six-axis yaw is not absolute"}

def euler_error_metrics(estimated,reference,align_initial_yaw=False):
    e=np.asarray(estimated,float);r=np.asarray(reference,float)
    if e.shape!=r.shape or e.ndim!=2 or e.shape[1]!=3 or len(e)==0:raise ValueError("Euler sequences must have the same non-zero Nx3 shape")
    d=_wrap_degrees(e-r)
    if align_initial_yaw:d[:,2]=_wrap_degrees(d[:,2]-d[0,2])
    return {"quaternion_deg":{"p50":None,"p95":None,"max":None},"roll_deg":metric_summary(np.abs(d[:,0])),"pitch_deg":metric_summary(np.abs(d[:,1])),"yaw_deg":metric_summary(np.abs(d[:,2])),"yaw_basis":"initial-yaw gauge aligned; not absolute yaw" if align_initial_yaw else "unaligned relative comparison; six-axis yaw is not absolute"}

def timing_metrics(rows):
    t=np.asarray(rows,dtype=float)[:,12];d=np.diff(t);p=d[d>0];nom=float(np.median(p)) if p.size else None
    gaps=p>(1.5*nom) if nom and nom>0 else np.zeros_like(p,bool)
    return {"start_time_s":float(t[0]),"end_time_s":float(t[-1]),"nominal_dt_s":nom,
      "largest_positive_dt_s":float(np.max(p)) if p.size else None,"gap_count":int(np.count_nonzero(gaps)),
      "nonpositive_time_steps":int(np.count_nonzero(d<=0))}

def fault_counter_deltas(rows):
    a=np.asarray(rows,dtype=float)
    return {name:int(round(float(a[-1,COUNTER_START+i]-a[0,COUNTER_START+i]))) for i,name in enumerate(COUNTER_COLUMNS)}

def best_fit_installation_rotation(source_vectors,target_vectors):
    s=np.asarray(source_vectors,float);t=np.asarray(target_vectors,float)
    if s.shape!=t.shape or s.ndim!=2 or s.shape[1]!=3:raise ValueError("paired gyro vectors must have matching shape (N, 3)")
    use=(np.linalg.norm(s,axis=1)>1e-9)&(np.linalg.norm(t,axis=1)>1e-9);s=s[use];t=t[use]
    if len(s)<2:raise ValueError("at least two non-zero paired gyro vectors are required")
    left,_,right=np.linalg.svd(s.T@t);rot=right.T@left.T
    if np.linalg.det(rot)<0:right[-1,:]*=-1;rot=right.T@left.T
    residual=(rot@s.T).T-t;angle=math.degrees(math.acos(float(np.clip((np.trace(rot)-1)/2,-1,1))))
    return {"matrix":rot.tolist(),"angle_deg":angle,"rms_residual":float(np.sqrt(np.mean(np.sum(residual*residual,axis=1)))),"pair_count":int(len(s))}

def _time_aligned_gyro_pairs(array):
    a=np.asarray(array,float);source_t=a[:,13];target_t=a[:,19];source=a[:,25:28];target=a[:,37:40]
    order=np.argsort(target_t);target_t=target_t[order];target=target[order];target_t,idx=np.unique(target_t,return_index=True);target=target[idx]
    if len(target_t)<2:raise ValueError("at least two distinct YIS timestamps are required")
    inside=(source_t>=target_t[0])&(source_t<=target_t[-1]);source_t=source_t[inside];source=source[inside]
    aligned=np.column_stack([np.interp(source_t,target_t,target[:,i]) for i in range(3)])
    dynamic=(np.linalg.norm(source,axis=1)>=10)&(np.linalg.norm(aligned,axis=1)>=10)
    return source[dynamic],aligned[dynamic]

def _read_raw_csv(path):
    with Path(path).open("r",newline="",encoding="utf-8") as f:
        r=csv.reader(f);header=next(r,None)
        if header!=CSV_HEADER:raise ValueError(f"CSV header does not exactly match the fixed {FLOAT_COUNT}-column schema")
        rows=[]
        for line,fields in enumerate(r,2):
            if len(fields)!=FLOAT_COUNT:raise ValueError(f"line {line}: expected {FLOAT_COUNT} columns, got {len(fields)}")
            row=[float(x) for x in fields]
            if not all(math.isfinite(x) for x in row):raise ValueError(f"line {line}: non-finite value")
            rows.append(row)
    if not rows:raise ValueError("raw CSV contains no data rows")
    return rows

def build_report(rows,align_initial_yaw=False):
    a=np.asarray(rows,float);reference=a[:,[11,9,10]]
    specs=[("icm45686_algorithm_vs_yis_reference",a[:,[2,0,1]],a[:,40]>0.5),
           ("icm42688_algorithm_vs_yis_reference",a[:,[5,3,4]],a[:,41]>0.5),
           ("yis_raw_algorithm_vs_yis_reference",a[:,[8,6,7]],a[:,42]>0.5)]
    ref_ok=np.all(np.isfinite(reference),axis=1);comparisons={};valid_any=np.zeros(len(a),bool)
    for name,estimated,ready in specs:
        valid=ready&ref_ok&np.all(np.isfinite(estimated),axis=1);valid_any|=valid
        comparisons[name]={"available":False,"reason":"no initialized Euler rows"} if not np.any(valid) else {"available":True,**euler_error_metrics(estimated[valid],reference[valid],align_initial_yaw)}
    try:s,t=_time_aligned_gyro_pairs(a);installation={"available":True,**best_fit_installation_rotation(s,t)}
    except ValueError as e:installation={"available":False,"reason":str(e)}
    return {"schema_float_count":FLOAT_COUNT,"row_count":len(rows),"attitude_valid_row_count":int(np.count_nonzero(valid_any)),
      "absolute_yaw_claimed":False,"initial_yaw_gauge_alignment":bool(align_initial_yaw),"comparisons":comparisons,
      "timing":timing_metrics(rows),"fault_counter_deltas":fault_counter_deltas(rows),
      "sample_count_deltas":{"icm45686":int(a[-1,15]-a[0,15]),"icm42688":int(a[-1,18]-a[0,18]),"yis106":int(a[-1,21]-a[0,21])},
      "best_fit_installation_rotation":installation}

def analyze_csv(raw_path,output_path=None,align_initial_yaw=False):
    raw_path=Path(raw_path);output_path=Path(output_path) if output_path else raw_path.with_name(raw_path.stem+"_analysis.json")
    if output_path.resolve()==raw_path.resolve():raise ValueError("analysis output must not overwrite the raw CSV")
    if output_path.parent.resolve()!=raw_path.parent.resolve():raise ValueError("analysis output must be a sibling of the raw CSV")
    report=build_report(_read_raw_csv(raw_path),align_initial_yaw)
    with output_path.open("x",encoding="utf-8") as f:json.dump(report,f,indent=2,sort_keys=True);f.write("\n")
    return output_path

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("input",type=Path);p.add_argument("--output",type=Path);p.add_argument("--align-initial-yaw",action="store_true");a=p.parse_args(argv)
    try:o=analyze_csv(a.input,a.output,a.align_initial_yaw)
    except (FileExistsError,ValueError) as e:p.error(str(e))
    print(o);return 0
if __name__=="__main__":raise SystemExit(main())
