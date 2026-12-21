package io.geopath3d.validation;

import java.util.List;

/** Result of validating a path. valid=false always carries at least one failure message. */
public record ValidationResult(boolean valid, List<String> failures, int segmentsChecked) {
    public ValidationResult {
        failures = failures == null ? List.of() : List.copyOf(failures);
        if (!valid && failures.isEmpty()) throw new IllegalArgumentException("invalid result needs a failure reason");
    }
    public static ValidationResult ok(int segmentsChecked) { return new ValidationResult(true, List.of(), segmentsChecked); }
    public static ValidationResult fail(String reason, int segmentsChecked) { return new ValidationResult(false, List.of(reason), segmentsChecked); }
    public static ValidationResult fail(List<String> reasons, int segmentsChecked) { return new ValidationResult(false, reasons, segmentsChecked); }
}
