package io.geopath3d.runtime;

/**
 * PHASE-27 P0-1.3/P0-2: gate that ties a planned schedule to the moment execution actually starts.
 *
 * A plan proved safety against absolute ticks [planStartTick, arrivalTick]. If the client clock
 * has moved past the schedule (publish/start latency), the old schedule must NOT be executed
 * blindly: either it is still fresh (within a small allowed lead) or it is rejected and must be
 * re-validated / re-planned. The dynamic revision the plan was validated against must also still
 * be the current one.
 */
public final class PlanScheduleGate {
    public record Verdict(boolean accepted, String reason) {
        public static Verdict ok() { return new Verdict(true, null); }
        public static Verdict reject(String reason) { return new Verdict(false, reason); }
    }

    private PlanScheduleGate() { }

    /**
     * @param timedPath        the schedule returned with the plan (may be null for legacy static plans)
     * @param nowTick          current absolute client tick
     * @param planDynamicRev   dynamic revision recorded in the timed path / result
     * @param currentDynamicRev current dynamic revision
     * @param allowedLead      max ticks the execution may start after the planned start tick
     */
    public static Verdict validate(TimedPath timedPath, long nowTick, long planDynamicRev,
                                   long currentDynamicRev, int allowedLead) {
        if (allowedLead < 0) throw new IllegalArgumentException("allowedLead must be >= 0");
        if (planDynamicRev >= 0 && planDynamicRev != currentDynamicRev) {
            return Verdict.reject("dynamic revision changed since planning: planned=" + planDynamicRev
                    + " current=" + currentDynamicRev);
        }
        if (timedPath == null) {
            // legacy path without a schedule: no timing claim, allowed (dynamic gate still applies)
            return Verdict.ok();
        }
        if (timedPath.dynamicRevision() >= 0 && timedPath.dynamicRevision() != currentDynamicRev) {
            return Verdict.reject("schedule dynamic revision changed: planned=" + timedPath.dynamicRevision()
                    + " current=" + currentDynamicRev);
        }
        if (nowTick < timedPath.planStartTick()) {
            return Verdict.reject("execution tick " + nowTick + " precedes planned start "
                    + timedPath.planStartTick());
        }
        long lead = nowTick - timedPath.planStartTick();
        if (lead > allowedLead) {
            return Verdict.reject("plan schedule expired: started " + lead + " ticks late (allowed "
                    + allowedLead + "); revalidate or replan");
        }
        return Verdict.ok();
    }

    /**
     * Absolute tick at which the action at {@code stepIndex} should start when execution began
     * at {@code executionStartTick} for a plan whose schedule starts at {@code timedPath.planStartTick()}.
     * This is the implementation of t_actionStart = t_plannedStart + sum(d_i + w_i) on the
     * actual execution clock: every executed action/wait takes exactly its scheduled ticks, so
     * the shift from the plan start carries through the whole schedule.
     */
    public static long expectedActionStartTick(TimedPath timedPath, long executionStartTick, int stepIndex) {
        if (timedPath == null || stepIndex < 0 || stepIndex >= timedPath.steps().size()) return -1;
        long shift = executionStartTick - timedPath.planStartTick();
        return timedPath.steps().get(stepIndex).startTick() + shift;
    }
}
