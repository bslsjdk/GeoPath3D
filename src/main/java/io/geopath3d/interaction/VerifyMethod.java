package io.geopath3d.interaction;

/** How mc-ai must verify an executed interaction against the real game state (contract §16). */
public enum VerifyMethod { BLOCK_CHANGED, ITEM_DELTA, SCREEN_OPENED, ENTITY_INTERACTED }
