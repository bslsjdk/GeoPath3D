package io.geopath3d.interaction;

import io.geopath3d.api.BlockPos;

/**
 * Structured post-condition for an interaction plan. mc-ai executes the action and verifies
 * the real game state with {@link #verifyMethod}; sending an operation is never success.
 */
public record Verification(BlockPos blockPos, String expectedState, int timeoutTicks,
                           VerifyMethod verifyMethod, String expectedItemDelta, String expectedScreen) {
    public Verification {
        if (expectedState == null) expectedState = "";
        if (timeoutTicks <= 0) throw new IllegalArgumentException("timeoutTicks must be > 0");
        if (verifyMethod == null) throw new IllegalArgumentException("verifyMethod required");
        if (expectedItemDelta == null) expectedItemDelta = "";
        if (expectedScreen == null) expectedScreen = "";
        if ((verifyMethod == VerifyMethod.BLOCK_CHANGED || verifyMethod == VerifyMethod.SCREEN_OPENED)
                && blockPos == null)
            throw new IllegalArgumentException(verifyMethod + " requires blockPos");
        if (verifyMethod == VerifyMethod.SCREEN_OPENED && expectedScreen.isBlank())
            throw new IllegalArgumentException("SCREEN_OPENED requires expectedScreen");
        if (verifyMethod == VerifyMethod.ENTITY_INTERACTED && expectedState.isBlank())
            throw new IllegalArgumentException("ENTITY_INTERACTED requires expectedState");
    }

    public static Verification blockChanged(BlockPos blockPos, String expectedState, int timeoutTicks) {
        return new Verification(blockPos, expectedState, timeoutTicks, VerifyMethod.BLOCK_CHANGED, "", "");
    }

    public static Verification screenOpened(BlockPos blockPos, String expectedState, String expectedScreen,
                                            int timeoutTicks) {
        return new Verification(blockPos, expectedState, timeoutTicks, VerifyMethod.SCREEN_OPENED, "", expectedScreen);
    }

    public static Verification entityInteracted(String expectedState, int timeoutTicks) {
        return new Verification(null, expectedState, timeoutTicks, VerifyMethod.ENTITY_INTERACTED, "", "");
    }

    public static Verification itemDelta(BlockPos blockPos, String expectedItemDelta, int timeoutTicks) {
        return new Verification(blockPos, "", timeoutTicks, VerifyMethod.ITEM_DELTA, expectedItemDelta, "");
    }
}
