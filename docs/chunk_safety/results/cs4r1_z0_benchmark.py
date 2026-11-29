import json, os, pathlib, statistics, sys, time
sys.path.insert(0, '/home/sachin/ur5e_ws/src/ur5e-robotiq-pickplace/scripts/chunk_safety')
import cs03_common as C
import cs3_cases as K
import cs3_filter as F
import cs3_geometry as G

model = G.load_model()
p0 = C.load_p0()
candidates = K.build_case('Z0', p0, recovery=False)['candidates']
assert len(candidates) == 6

def run(label):
    load_before = os.getloadavg()
    cpu0 = time.process_time()
    wall0 = time.perf_counter()
    decisions = [F.evaluate(c, F.CS3_ZONE, model, p0) for c in candidates]
    wall = time.perf_counter() - wall0
    cpu = time.process_time() - cpu0
    row = dict(label=label, wall_s=wall, process_cpu_s=cpu,
               candidate_latency_s=[d.processing_latency_s for d in decisions],
               max_candidate_latency_s=max(d.processing_latency_s for d in decisions),
               geometry_evaluations=sum(d.clearance.samples for d in decisions),
               geometry_evaluations_per_candidate=[d.clearance.samples for d in decisions],
               adoption_states=[d.start_states_evaluated for d in decisions],
               accepted=[d.accepted for d in decisions],
               loadavg_before=load_before, loadavg_after=os.getloadavg())
    print(json.dumps(row), flush=True)
    return row

warmup = run('warmup')
rows = [run(f'measured_{i}') for i in range(1,11)]

def summary(key):
    x=sorted(row[key] for row in rows)
    return dict(min=x[0],median=statistics.median(x),p95=x[8]+0.55*(x[9]-x[8]),max=x[-1])
result=dict(warmup=warmup, measured=rows, summary={k:summary(k) for k in ('wall_s','process_cpu_s','max_candidate_latency_s')})
out=pathlib.Path('/tmp/cs4r1_z0_benchmark_20261129.json')
out.write_text(json.dumps(result,indent=2)+'\n')
print('RESULT_FILE',out,flush=True)
print('SUMMARY',json.dumps(result['summary']),flush=True)
