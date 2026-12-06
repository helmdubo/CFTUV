//! Фазовые таймеры raw-операции Density (фича `profile`, в продуктовом колесе выключена): куда уходит время спеки.
//!
//! Без фичи `span` — пустой тип без `Drop`, и вызов исчезает при сборке. Таймеры вложены (`COMPUTE` содержит прочие), счёт —
//! диагностика, ни одно решение его не читает.

pub const COMPUTE: usize = 0;
pub const RAW_GEOMETRY: usize = 1;
pub const TURN_WITNESS: usize = 2;
pub const NOISE: usize = 3;
pub const SELECTION: usize = 4;
pub const IDEAL_EVALUATION: usize = 5;
pub const IDEAL_PRINCIPAL: usize = 6;
pub const IDEAL_COUNT_FEASIBLE: usize = 7;
pub const IDEAL_CANONICAL_CANDIDATE: usize = 8;
pub const IDEAL_CANONICAL: usize = 9;
pub const FEASIBLE: usize = 10;
pub const LIFT_LAW: usize = 11;
pub const IDEAL_SOURCE: usize = 12;
pub const FINISH: usize = 13;
pub const FINISH_DIRECTIONS: usize = 14;
pub const FINISH_ROTATION: usize = 15;
pub const BIND: usize = 16;
pub const BIND_LITERALS: usize = 17;
pub const BIND_ATTEMPTS: usize = 18;
pub const BATCH: usize = 19;

pub const NAMES: [&str; 20] = [
    "COMPUTE",
    "RAW_GEOMETRY",
    "TURN_WITNESS",
    "NOISE",
    "SELECTION",
    "IDEAL_EVALUATION",
    "IDEAL_PRINCIPAL",
    "IDEAL_COUNT_FEASIBLE",
    "IDEAL_CANONICAL_CANDIDATE",
    "IDEAL_CANONICAL",
    "FEASIBLE",
    "LIFT_LAW",
    "IDEAL_SOURCE",
    "FINISH",
    "FINISH_DIRECTIONS",
    "FINISH_ROTATION",
    "BIND",
    "BIND_LITERALS",
    "BIND_ATTEMPTS",
    "BATCH",
];

#[cfg(feature = "profile")]
mod enabled {
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::time::Instant;

    static NANOS: [AtomicU64; super::NAMES.len()] = [const { AtomicU64::new(0) }; super::NAMES.len()];
    static CALLS: [AtomicU64; super::NAMES.len()] = [const { AtomicU64::new(0) }; super::NAMES.len()];

    pub struct Span(usize, Instant);
    impl Drop for Span {
        fn drop(&mut self) {
            NANOS[self.0].fetch_add(self.1.elapsed().as_nanos() as u64, Ordering::Relaxed);
            CALLS[self.0].fetch_add(1, Ordering::Relaxed);
        }
    }
    pub fn span(phase: usize) -> Span {
        Span(phase, Instant::now())
    }
    /// `(имя, вызовы, наносекунды)` каждой фазы с прошлого чтения; счёт обнуляется.
    pub fn take() -> Vec<(&'static str, u64, u64)> {
        super::NAMES
            .iter()
            .enumerate()
            .map(|(index, name)| (*name, CALLS[index].swap(0, Ordering::Relaxed), NANOS[index].swap(0, Ordering::Relaxed)))
            .collect()
    }
}
#[cfg(feature = "profile")]
pub use enabled::{span, take, Span};

#[cfg(not(feature = "profile"))]
pub struct Span;
#[cfg(not(feature = "profile"))]
impl Drop for Span {
    // Пустой `Drop`: явное `drop(span)` закрывает фазу одинаково с фичей и без неё.
    #[inline(always)]
    fn drop(&mut self) {}
}
#[cfg(not(feature = "profile"))]
#[inline(always)]
pub fn span(_phase: usize) -> Span {
    Span
}
