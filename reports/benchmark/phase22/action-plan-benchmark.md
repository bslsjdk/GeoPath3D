# GeoPath3D Phase-22 action planning benchmark
warmup=5 measured=30 p99=only-when-measured>=100 (not reported here) percentile=nearest-rank
jvm=21.0.13.1 maxHeap=1073741824

## baseline (pre-filter + failure cache disabled)
scenario=flat pathExpected=true pathOk=true
  planP50=1.79ms planP95=3.31ms planP99=not-reported(measured=30<100) planMax=23.18ms
  peakHeap=25133832 gcCount=1 gcTimeMs=18
  avgExpanded=0.0 avgGenerated=2.0 avgAccepted=1.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=34.0 avgVerifyTicks=34.0 avgCacheHits=1.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=1.65 simulation=0.16 verification=1.35 search=0.00 reconstruct=0.00

scenario=obstacle pathExpected=true pathOk=true
  planP50=1.56ms planP95=5.41ms planP99=not-reported(measured=30<100) planMax=9.06ms
  peakHeap=43179016 gcCount=0 gcTimeMs=0
  avgExpanded=0.0 avgGenerated=2.0 avgAccepted=1.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=34.0 avgVerifyTicks=34.0 avgCacheHits=1.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=1.22 simulation=0.19 verification=0.85 search=0.00 reconstruct=0.00

scenario=stairs pathExpected=true pathOk=true
  planP50=333.85ms planP95=393.43ms planP99=not-reported(measured=30<100) planMax=410.95ms
  peakHeap=313291056 gcCount=67 gcTimeMs=643
  avgExpanded=77.0 avgGenerated=7042.0 avgAccepted=964.0 avgRejected=6058.0 avgFiltered=0.0
  avgSimTicks=114856.0 avgVerifyTicks=15143.0 avgCacheHits=20.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=318.64 simulation=180.06 verification=104.38 search=324.46 reconstruct=0.53

scenario=jump pathExpected=true pathOk=true
  planP50=0.28ms planP95=0.34ms planP99=not-reported(measured=30<100) planMax=0.51ms
  peakHeap=83900072 gcCount=0 gcTimeMs=0
  avgExpanded=0.0 avgGenerated=2.0 avgAccepted=1.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=19.0 avgVerifyTicks=19.0 avgCacheHits=1.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=0.14 simulation=0.02 verification=0.09 search=0.00 reconstruct=0.00

scenario=mixed pathExpected=true pathOk=true
  planP50=164.26ms planP95=185.59ms planP99=not-reported(measured=30<100) planMax=188.06ms
  peakHeap=324204352 gcCount=27 gcTimeMs=339
  avgExpanded=37.0 avgGenerated=3402.0 avgAccepted=470.0 avgRejected=2916.0 avgFiltered=0.0
  avgSimTicks=61667.0 avgVerifyTicks=7431.0 avgCacheHits=16.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=161.51 simulation=94.81 verification=49.24 search=164.18 reconstruct=0.36

scenario=nopath pathExpected=false pathOk=true
  planP50=254.85ms planP95=271.62ms planP99=not-reported(measured=30<100) planMax=272.42ms
  peakHeap=335126776 gcCount=42 gcTimeMs=446
  avgExpanded=63.0 avgGenerated=0.0 avgAccepted=0.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=0.0 avgVerifyTicks=0.0 avgCacheHits=0.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=0.00 simulation=0.00 verification=0.00 search=252.51 reconstruct=0.00

scenario=many-failing pathExpected=true pathOk=true
  planP50=752.89ms planP95=811.53ms planP99=not-reported(measured=30<100) planMax=822.39ms
  peakHeap=334643944 gcCount=130 gcTimeMs=1286
  avgExpanded=97.0 avgGenerated=8860.0 avgAccepted=1025.0 avgRejected=7829.0 avgFiltered=0.0
  avgSimTicks=205122.0 avgVerifyTicks=16076.0 avgCacheHits=6.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=725.67 simulation=532.67 verification=136.89 search=731.24 reconstruct=1.23


## optimized
scenario=flat pathExpected=true pathOk=true
  planP50=0.39ms planP95=0.55ms planP99=not-reported(measured=30<100) planMax=0.63ms
  peakHeap=182622112 gcCount=0 gcTimeMs=0
  avgExpanded=0.0 avgGenerated=2.0 avgAccepted=1.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=34.0 avgVerifyTicks=34.0 avgCacheHits=1.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=0.23 simulation=0.04 verification=0.13 search=0.00 reconstruct=0.00

scenario=obstacle pathExpected=true pathOk=true
  planP50=0.43ms planP95=0.58ms planP99=not-reported(measured=30<100) planMax=0.65ms
  peakHeap=207787936 gcCount=0 gcTimeMs=0
  avgExpanded=0.0 avgGenerated=2.0 avgAccepted=1.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=34.0 avgVerifyTicks=34.0 avgCacheHits=1.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=0.25 simulation=0.05 verification=0.15 search=0.00 reconstruct=0.00

scenario=stairs pathExpected=true pathOk=true
  planP50=294.92ms planP95=368.00ms planP99=not-reported(measured=30<100) planMax=390.33ms
  peakHeap=372428104 gcCount=48 gcTimeMs=583
  avgExpanded=77.0 avgGenerated=7042.0 avgAccepted=964.0 avgRejected=6039.0 avgFiltered=4777.0
  avgSimTicks=37322.0 avgVerifyTicks=15143.0 avgCacheHits=20.0 avgFailureCacheHits=19.0
  T_plan_ms avg: candidate=292.89 simulation=62.43 verification=102.09 search=299.23 reconstruct=0.46

scenario=jump pathExpected=true pathOk=true
  planP50=0.21ms planP95=0.30ms planP99=not-reported(measured=30<100) planMax=0.35ms
  peakHeap=161661880 gcCount=0 gcTimeMs=0
  avgExpanded=0.0 avgGenerated=2.0 avgAccepted=1.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=19.0 avgVerifyTicks=19.0 avgCacheHits=1.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=0.11 simulation=0.02 verification=0.08 search=0.00 reconstruct=0.00

scenario=mixed pathExpected=true pathOk=true
  planP50=115.87ms planP95=145.50ms planP99=not-reported(measured=30<100) planMax=148.16ms
  peakHeap=341314040 gcCount=17 gcTimeMs=198
  avgExpanded=37.0 avgGenerated=3402.0 avgAccepted=470.0 avgRejected=2897.0 avgFiltered=2416.0
  avgSimTicks=18467.0 avgVerifyTicks=7431.0 avgCacheHits=16.0 avgFailureCacheHits=19.0
  T_plan_ms avg: candidate=114.03 simulation=29.76 verification=46.83 search=117.00 reconstruct=0.33

scenario=nopath pathExpected=false pathOk=true
  planP50=108.21ms planP95=155.51ms planP99=not-reported(measured=30<100) planMax=164.66ms
  peakHeap=395512808 gcCount=17 gcTimeMs=316
  avgExpanded=63.0 avgGenerated=0.0 avgAccepted=0.0 avgRejected=0.0 avgFiltered=0.0
  avgSimTicks=0.0 avgVerifyTicks=0.0 avgCacheHits=0.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=0.00 simulation=0.00 verification=0.00 search=119.98 reconstruct=0.00

scenario=many-failing pathExpected=true pathOk=true
  planP50=307.80ms planP95=327.96ms planP99=not-reported(measured=30<100) planMax=330.86ms
  peakHeap=355454512 gcCount=44 gcTimeMs=491
  avgExpanded=97.0 avgGenerated=8860.0 avgAccepted=1025.0 avgRejected=7829.0 avgFiltered=7593.0
  avgSimTicks=43500.0 avgVerifyTicks=16076.0 avgCacheHits=6.0 avgFailureCacheHits=0.0
  T_plan_ms avg: candidate=292.18 simulation=125.34 verification=128.29 search=299.79 reconstruct=1.15


