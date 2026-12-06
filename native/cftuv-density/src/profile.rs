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
pub const BIND_LAWS: usize = 20;
pub const BIND_WINDOWS: usize = 21;
pub const BIND_TERMINATION: usize = 22;
pub const BIND_SEALED: usize = 23;
pub const BIND_SEARCH: usize = 24;
pub const LAWS_ENVELOPE_INTERVAL: usize = 25;
pub const LAWS_ENVELOPE_ENCLOSURE: usize = 26;
pub const LAWS_SIGN: usize = 27;
pub const LAWS_NONZERO: usize = 28;
pub const LAWS_DIVIDE: usize = 29;
pub const LAWS_RESIDUAL: usize = 30;
pub const LAWS_ROTATE: usize = 31;
pub const LAWS_BAND: usize = 32;
pub const LAWS_DOT: usize = 33;
pub const LAWS_SHELL: usize = 34;
pub const LAWS_LOCAL_CANDIDATE: usize = 35;
pub const LAWS_OBJECTIVE: usize = 36;
pub const LAWS_EDGE: usize = 37;
pub const LAWS_COMPARE: usize = 38;
pub const FAN_MATH: usize = 39;
pub const FAN_MATH_SETUP: usize = 40;

pub const NAMES: [&str; 41] = [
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
    "BIND_LAWS",
    "BIND_WINDOWS",
    "BIND_TERMINATION",
    "BIND_SEALED",
    "BIND_SEARCH",
    "LAWS_ENVELOPE_INTERVAL",
    "LAWS_ENVELOPE_ENCLOSURE",
    "LAWS_SIGN",
    "LAWS_NONZERO",
    "LAWS_DIVIDE",
    "LAWS_RESIDUAL",
    "LAWS_ROTATE",
    "LAWS_BAND",
    "LAWS_DOT",
    "LAWS_SHELL",
    "LAWS_LOCAL_CANDIDATE",
    "LAWS_OBJECTIVE",
    "LAWS_EDGE",
    "LAWS_COMPARE",
    "FAN_MATH",
    "FAN_MATH_SETUP",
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
