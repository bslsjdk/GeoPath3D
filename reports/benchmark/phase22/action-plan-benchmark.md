# GeoPath3D Phase-22 action planning benchmark
warmup=5 measured=30 p99=only-when-measured>=100 (not reported here) percentile=nearest-rank
jvm=21.0.13.1 maxHeap=1073741824

## baseline (pre-filter + failure cache disabled)
scenario=flat pathExpected=true pathOk=true
  planP50=2.94ms planP95=6.21ms planP99=not-reported(measured=30<100) planMax=18.09ms
  peakHeap=24651448 gcCount=1 gcTimeMs=13
  avgExpanded=0.0 avgGenerated=2.0 avgAccepted=1.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=34.0 avgVerifyTicks=34.0 avgCacheHits=1.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=1.51 simulation=0.28 verification=1.00 search=0.00 reconstruct=0.00

scenario=obstacle pathExpected=true pathOk=true
  planP50=2.40ms planP95=3.35ms planP99=not-reported(measured=30<100) planMax=3.71ms
  peakHeap=43155584 gcCount=0 gcTimeMs=0
  avgExpanded=0.0 avgGenerated=2.0 avgAccepted=1.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=34.0 avgVerifyTicks=34.0 avgCacheHits=1.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=1.29 simulation=0.22 verification=0.85 search=0.00 reconstruct=0.00

scenario=stairs pathExpected=true pathOk=true
  planP50=244.38ms planP95=273.65ms planP99=not-reported(measured=30<100) planMax=300.37ms
  peakHeap=316797608 gcCount=51 gcTimeMs=664
  avgExpanded=56.0 avgGenerated=5131.0 avgAccepted=701.0 avgRejected=4410.0 avgFiltered=0.0
  avgSimTicks=83835.0 avgVerifyTicks=11042.0 avgCacheHits=20.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=232.49 simulation=131.98 verification=77.11 search=236.91 reconstruct=0.48

scenario=jump pathExpected=true pathOk=true
  planP50=0.24ms planP95=0.32ms planP99=not-reported(measured=30<100) planMax=0.34ms
  peakHeap=247507288 gcCount=0 gcTimeMs=0
  avgExpanded=0.0 avgGenerated=2.0 avgAccepted=1.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=19.0 avgVerifyTicks=19.0 avgCacheHits=1.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=0.12 simulation=0.02 verification=0.08 search=0.00 reconstruct=0.00

scenario=mixed pathExpected=true pathOk=true
  planP50=94.21ms planP95=119.07ms planP99=not-reported(measured=30<100) planMax=129.24ms
  peakHeap=346511832 gcCount=17 gcTimeMs=197
  avgExpanded=23.0 avgGenerated=2128.0 avgAccepted=291.0 avgRejected=1821.0 avgFiltered=0.0
  avgSimTicks=38680.0 avgVerifyTicks=4620.0 avgCacheHits=16.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=95.00 simulation=55.79 verification=28.14 search=96.93 reconstruct=0.36

scenario=nopath pathExpected=false pathOk=true
  planP50=243.27ms planP95=292.92ms planP99=not-reported(measured=30<100) planMax=296.28ms
  peakHeap=351794504 gcCount=38 gcTimeMs=510
  avgExpanded=63.0 avgGenerated=0.0 avgAccepted=0.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=0.0 avgVerifyTicks=0.0 avgCacheHits=0.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=0.00 simulation=0.00 verification=0.00 search=246.97 reconstruct=0.00

scenario=many-failing pathExpected=true pathOk=true
  planP50=647.16ms planP95=724.43ms planP99=not-reported(measured=30<100) planMax=739.76ms
  peakHeap=362339912 gcCount=107 gcTimeMs=1201
  avgExpanded=91.0 avgGenerated=8314.0 avgAccepted=970.0 avgRejected=7338.0 avgFiltered=0.0
  avgSimTicks=189592.0 avgVerifyTicks=15233.0 avgCacheHits=6.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=643.19 simulation=467.20 verification=122.85 search=649.21 reconstruct=1.16


## optimized
scenario=flat pathExpected=true pathOk=true
  planP50=0.36ms planP95=0.69ms planP99=not-reported(measured=30<100) planMax=0.71ms
  peakHeap=301749680 gcCount=0 gcTimeMs=0
  avgExpanded=0.0 avgGenerated=2.0 avgAccepted=1.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=34.0 avgVerifyTicks=34.0 avgCacheHits=1.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=0.23 simulation=0.04 verification=0.13 search=0.00 reconstruct=0.00

scenario=obstacle pathExpected=true pathOk=true
  planP50=0.35ms planP95=0.61ms planP99=not-reported(measured=30<100) planMax=0.84ms
  peakHeap=326391216 gcCount=0 gcTimeMs=0
  avgExpanded=0.0 avgGenerated=2.0 avgAccepted=1.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=34.0 avgVerifyTicks=34.0 avgCacheHits=1.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=0.19 simulation=0.03 verification=0.14 search=0.00 reconstruct=0.00

scenario=stairs pathExpected=true pathOk=true
  planP50=233.38ms planP95=251.97ms planP99=not-reported(measured=30<100) planMax=255.71ms
  peakHeap=380712800 gcCount=37 gcTimeMs=535
  avgExpanded=56.0 avgGenerated=5131.0 avgAccepted=701.0 avgRejected=4391.0 avgFiltered=3301.0
  avgSimTicks=30163.0 avgVerifyTicks=11042.0 avgCacheHits=20.0 avgFailureCacheHits=19.0
  T_plan_ms avg: candidate=228.63 simulation=53.04 verification=77.85 search=233.95 reconstruct=0.42

scenario=jump pathExpected=true pathOk=true
  planP50=0.19ms planP95=0.24ms planP99=not-reported(measured=30<100) planMax=0.27ms
  peakHeap=38178032 gcCount=0 gcTimeMs=0
  avgExpanded=0.0 avgGenerated=2.0 avgAccepted=1.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=19.0 avgVerifyTicks=19.0 avgCacheHits=1.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=0.10 simulation=0.02 verification=0.07 search=0.00 reconstruct=0.00

scenario=mixed pathExpected=true pathOk=true
  planP50=68.91ms planP95=97.40ms planP99=not-reported(measured=30<100) planMax=102.19ms
  peakHeap=386696176 gcCount=11 gcTimeMs=53
  avgExpanded=23.0 avgGenerated=2128.0 avgAccepted=291.0 avgRejected=1802.0 avgFiltered=1436.0
  avgSimTicks=12691.0 avgVerifyTicks=4620.0 avgCacheHits=16.0 avgFailureCacheHits=19.0
  T_plan_ms avg: candidate=67.49 simulation=18.09 verification=28.04 search=69.76 reconstruct=0.33

scenario=nopath pathExpected=false pathOk=true
  planP50=113.01ms planP95=143.32ms planP99=not-reported(measured=30<100) planMax=161.10ms
  peakHeap=376524304 gcCount=17 gcTimeMs=247
  avgExpanded=63.0 avgGenerated=0.0 avgAccepted=0.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=0.0 avgVerifyTicks=0.0 avgCacheHits=0.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=0.00 simulation=0.00 verification=0.00 search=114.97 reconstruct=0.00

scenario=many-failing pathExpected=true pathOk=true
  planP50=278.01ms planP95=324.50ms planP99=not-reported(measured=30<100) planMax=345.33ms
  peakHeap=384131552 gcCount=45 gcTimeMs=574
  avgExpanded=91.0 avgGenerated=8314.0 avgAccepted=970.0 avgRejected=7338.0 avgFiltered=7125.0
  avgSimTicks=39890.0 avgVerifyTicks=15233.0 avgCacheHits=6.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=256.64 simulation=107.26 verification=114.71 search=263.74 reconstruct=1.14


