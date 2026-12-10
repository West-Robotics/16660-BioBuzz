//! Persistent hopper inventory, separating ejections from confirmed scores.

use crate::globals::MAX_BALLS_HELD;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HopperInventory {
    capacity: i32,
    held: i32,
    attempted: i32,
    confirmed: i32,
}

impl HopperInventory {
    pub const fn new() -> Self {
        Self::with_capacity(MAX_BALLS_HELD)
    }

    pub const fn with_capacity(capacity: i32) -> Self {
        Self {
            capacity,
            held: 0,
            attempted: 0,
            confirmed: 0,
        }
    }

    /// Balls physically in the hopper right now.
    pub fn held(&self) -> i32 {
        self.held
    }

    /// Loader-ejected balls this match, whether they scored or missed.
    pub fn attempted(&self) -> i32 {
        self.attempted
    }

    /// Shots confirmed by the flywheel RPM-dip signature.
    pub fn confirmed(&self) -> i32 {
        self.confirmed
    }

    pub fn total_scored(&self) -> i32 {
        self.confirmed
    }

    pub fn remaining_capacity(&self) -> i32 {
        self.capacity - self.held.min(self.capacity)
    }

    pub fn is_full(&self) -> bool {
        self.held >= self.capacity
    }

    pub fn is_empty(&self) -> bool {
        self.held <= 0
    }

    /// Adds up to the remaining capacity and returns the number actually added.
    pub fn add_collected(&mut self, n: i32) -> i32 {
        let add = n.clamp(0, self.remaining_capacity());
        self.held += add;
        add
    }

    /// Adds one flower ball, returning false without changes when full.
    pub fn add_flower(&mut self) -> bool {
        if self.is_full() {
            return false;
        }
        self.held += 1;
        true
    }

    /// Ejects up to `held`; misses still reduce physical retained inventory.
    pub fn eject(&mut self, n: i32) -> i32 {
        let ejected = n.clamp(0, self.held);
        self.held -= ejected;
        self.attempted = self.attempted.wrapping_add(ejected);
        ejected
    }

    /// Confirms non-negative scores, capped by total attempted ejections.
    pub fn confirm(&mut self, n: i32) {
        self.confirmed = self.confirmed.wrapping_add(n.max(0)).min(self.attempted);
    }
}

impl Default for HopperInventory {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn starts_empty_with_nothing_scored() {
        let inventory = HopperInventory::new();
        assert_eq!(inventory.held(), 0);
        assert_eq!(inventory.attempted(), 0);
        assert_eq!(inventory.confirmed(), 0);
        assert_eq!(inventory.total_scored(), 0);
        assert!(inventory.is_empty());
        assert!(!inventory.is_full());
        assert_eq!(inventory.remaining_capacity(), MAX_BALLS_HELD);
    }

    #[test]
    fn collected_balls_are_capped_by_remaining_capacity() {
        let mut inventory = HopperInventory::new();
        assert_eq!(inventory.add_collected(4), 4);
        assert_eq!(inventory.held(), MAX_BALLS_HELD);
        assert!(inventory.is_full());
        assert_eq!(inventory.remaining_capacity(), 0);
        assert_eq!(inventory.add_collected(2), 0);
        assert_eq!(inventory.held(), MAX_BALLS_HELD);
    }

    #[test]
    fn collection_caps_across_cycles() {
        let mut inventory = HopperInventory::new();
        inventory.add_collected(3);
        inventory.add_collected(3);
        assert_eq!(inventory.held(), MAX_BALLS_HELD);
        assert_eq!(inventory.remaining_capacity(), 0);
    }

    #[test]
    fn flower_adds_one_ball_and_is_rejected_when_full() {
        let mut inventory = HopperInventory::new();
        assert!(inventory.add_flower());
        assert_eq!(inventory.held(), 1);
        inventory.add_collected(MAX_BALLS_HELD - 1);
        assert!(inventory.is_full());
        assert!(!inventory.add_flower());
        assert_eq!(inventory.held(), MAX_BALLS_HELD);
    }

    #[test]
    fn inventory_persists_across_an_align_failure() {
        let mut inventory = HopperInventory::new();
        inventory.add_collected(MAX_BALLS_HELD);
        assert_eq!(inventory.held(), MAX_BALLS_HELD);
        assert_eq!(inventory.remaining_capacity(), 0);
        assert_eq!(inventory.add_collected(1), 0);
    }

    #[test]
    fn attempted_and_confirmed_are_tracked_separately() {
        let mut inventory = HopperInventory::new();
        inventory.add_collected(4);
        assert_eq!(inventory.eject(inventory.held()), 4);
        assert_eq!(inventory.held(), 0);
        assert_eq!(inventory.attempted(), 4);
        inventory.confirm(2);
        assert_eq!(inventory.confirmed(), 2);
        assert_eq!(inventory.total_scored(), 2);
        assert_eq!(inventory.attempted(), 4);
        assert_eq!(inventory.held(), 0);
    }

    #[test]
    fn missed_shots_create_no_phantom_inventory_or_score() {
        let mut inventory = HopperInventory::new();
        inventory.add_collected(4);
        inventory.eject(4);
        inventory.confirm(0);
        assert_eq!(inventory.held(), 0);
        assert_eq!(inventory.attempted(), 4);
        assert_eq!(inventory.confirmed(), 0);
        assert_eq!(inventory.total_scored(), 0);
    }

    #[test]
    fn eject_is_capped_by_held() {
        let mut inventory = HopperInventory::new();
        inventory.add_collected(2);
        assert_eq!(inventory.eject(5), 2);
        assert_eq!(inventory.held(), 0);
        assert_eq!(inventory.attempted(), 2);
    }

    #[test]
    fn confirm_never_exceeds_attempted() {
        let mut inventory = HopperInventory::new();
        inventory.add_collected(1);
        inventory.eject(1);
        inventory.confirm(5);
        assert_eq!(inventory.confirmed(), 1);
        assert_eq!(inventory.total_scored(), 1);
        assert_eq!(inventory.attempted(), 1);
    }

    #[test]
    fn partial_fire_keeps_the_remainder_for_next_cycle() {
        let mut inventory = HopperInventory::new();
        inventory.add_collected(4);
        assert_eq!(inventory.eject(2), 2);
        assert_eq!(inventory.held(), 2);
        inventory.confirm(2);
        assert_eq!(inventory.total_scored(), 2);
    }

    #[test]
    fn negative_collection_ejection_and_confirmation_do_nothing() {
        let mut inventory = HopperInventory::new();
        assert_eq!(inventory.add_collected(-2), 0);
        assert_eq!(inventory.eject(-2), 0);
        inventory.confirm(-2);
        assert_eq!(inventory, HopperInventory::new());
    }
}
