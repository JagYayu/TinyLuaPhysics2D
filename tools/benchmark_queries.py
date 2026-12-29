"""Microbenchmarks for dense all-hit queries and sparse CCD. Run after build.py."""
import argparse
import hashlib
import importlib
import math
import statistics
import sys
import time

from benchmark import cpu_name, ENGINE_PATH

SETUP = """
local T, mode, n = ...
local W = T.World
local w = W.create({gridSize=2})
W.setGravity(w,0,0)
W.setSleepingEnabled(w,false)
local function shape(x,y,moving)
    local b = moving and W.createDynamicBody(w) or W.createStaticBody(w)
    W.setBodyPosition(w,b,x,y)
    if mode == "triggers" then
        local t = W.createTrigger(w)
        W.setTriggerShapeCircle(w,t,0.25)
        W.setTriggerBody(w,t,b)
    else
        local c = W.createCollider(w)
        W.setColliderShapeCircle(w,c,0.25)
        W.setColliderBody(w,c,b)
    end
    return b
end
if mode == "ccd" then
    -- Parallel lanes. One static target per lane exercises real TOI tests.
    local actors = {}
    for i=1,n do
        actors[i] = shape(i*4,-5,true)
        W.setBodyCCD(w,actors[i],true)
        shape(i*4,0,false)
    end
    return function()
        for i=1,n do
            W.setBodyPosition(w,actors[i],i*4,-5)
            W.setBodyVelocity(w,actors[i],0,600)
        end
    end, function()
        W.step(w,1/60)
        assert(W.getContactCount(w)==n)
    end
elseif mode == "miss" then
    local b = shape(0,4,true)
    for i=1,n do shape(i*3,0,false) end
    return function() collectgarbage("collect"); return collectgarbage("count") end, function(y)
        for i=1,n do
            W.setBodyPosition(w,b,i*3+0.4,y)
            W.step(w,1/60)
            assert(W.getContactCount(w)==0)
        end
    end
end
for i=n,1,-1 do shape(i*2,0,false) end
return function() end, function()
    local hits = W.castRayHits(w,0,0,1,0,nil,nil,mode=="colliders",mode=="triggers")
    assert(#hits==n and hits[1].id==n and hits[n].id==1)
end
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', choices=['lua54', 'luajit21'], default='lua54')
    parser.add_argument('--samples', type=int, default=31)
    args = parser.parse_args()
    if args.samples < 2:
        parser.error('at least two samples required')
    source = ENGINE_PATH.read_bytes()
    print(args.runtime, cpu_name(), 'engine SHA-256', hashlib.sha256(source).hexdigest())
    vm = importlib.import_module('lupa.' + args.runtime).LuaRuntime()

    # Count admitted candidates and narrow-phase sweeps in a separate untimed
    # Lua VM. The timed loop executes the unmodified distribution.
    counted = source.decode('utf-8')
    for marker, counter in [('ccdCandidateList[count] = cid', 'candidates'),
                            ('local hit, hnx, hny = sweepBodies(', 'sweeps')]:
        if counted.count(marker) != 1:
            sys.exit('Update instrumentation point: ' + marker)
        counted = counted.replace(marker, f'{counter} = {counter} + 1\n' + marker)
    print('scenario count median_ms p95_ms candidates sweeps')
    for mode in ('colliders', 'triggers', 'ccd'):
        for n in ([8, 64, 256] if mode == 'ccd' else [1, 10, 100, 1000]):
            setup, run = vm.execute(SETUP, vm.execute(source), mode, n)
            durations = []
            for i in range(args.samples + 3):
                setup()
                start = time.perf_counter_ns()
                run()
                if i >= 3:
                    durations.append((time.perf_counter_ns() - start) / 1e6)
            counts = '- -'
            if mode == 'ccd':
                debug = importlib.import_module('lupa.' + args.runtime).LuaRuntime()
                reset, step = debug.execute(SETUP, debug.execute(counted), mode, n)
                reset()
                debug.execute('candidates, sweeps = 0, 0')
                step()
                counts = f'{debug.globals().candidates} {debug.globals().sweeps}'
            p95 = sorted(durations)[math.ceil(0.95 * len(durations)) - 1]
            print(mode, n, f'{statistics.median(durations):.4f}', f'{p95:.4f}', counts, flush=True)
    heap, move = vm.execute(SETUP, vm.execute(source), 'miss', 1000)
    move(4)
    before = heap()
    move(0.4)
    move(4)
    print('1000 near misses, retained KiB after GC', round(heap() - before, 1))


if __name__ == '__main__':
    main()
