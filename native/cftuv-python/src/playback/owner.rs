//! All contour variants and jobs sharing one base agree on its final release.
use std::ops::Deref;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use cftuv_session::playback::{rim, Frame};

pub(super) struct FrameOwner {
    frame: Option<Arc<Frame>>,
    answered_commit: AtomicBool,
    pub(super) gather: Option<Arc<rim::Gather>>,
    visible_layout: Option<String>,
}

impl FrameOwner {
    pub(super) fn new(frame: Arc<Frame>) -> Arc<Self> {
        Self::display(frame, None)
    }

    pub(super) fn display(frame: Arc<Frame>, display: Option<rim::Display>) -> Arc<Self> {
        let (gather, visible_layout) = match display {
            Some(r) if r.sample.is_some() => (r.gather, Some(r.digest)),
            _ => (None, None),
        };
        Arc::new(Self {
            frame: Some(frame),
            answered_commit: AtomicBool::new(false),
            gather,
            visible_layout,
        })
    }

    // The checked frame keeps the very same sample and only rebases its
    // trust ledger. Preserve the visible corner layout across that handoff.
    pub(super) fn checked(&self, frame: Arc<Frame>) -> Arc<Self> {
        Arc::new(Self {
            frame: Some(frame),
            answered_commit: AtomicBool::new(false),
            gather: self.gather.clone(),
            visible_layout: self.visible_layout.clone(),
        })
    }

    pub(super) fn visible_layout(&self) -> &str {
        self.visible_layout
            .as_deref()
            .unwrap_or(&self.layout_digest)
    }

    pub(super) fn commit_answered(&self) {
        self.answered_commit.store(true, Ordering::Release);
    }
}

impl Deref for FrameOwner {
    type Target = Frame;

    fn deref(&self) -> &Frame {
        self.frame
            .as_deref()
            .expect("only final drop takes the frame")
    }
}

// At most one extra sample and its commit records, including queued work across pools.
static BUSY: AtomicBool = AtomicBool::new(false);

struct Permit;

impl Drop for Permit {
    fn drop(&mut self) {
        BUSY.store(false, Ordering::Release);
    }
}

impl Drop for FrameOwner {
    fn drop(&mut self) {
        if !*self.answered_commit.get_mut() || std::thread::panicking() {
            return;
        }
        let Some(frame) = self.frame.take().and_then(Arc::into_inner) else {
            return;
        };
        if frame.session().check().is_err()
            || BUSY
                .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
                .is_err()
        {
            return;
        }
        let permit = Permit;
        let pool = frame.pool().clone();
        // Domain origins own the full provenance trees through both the sample
        // and outcomes. Keep the session, pool and all host objects out of the job.
        let data = (frame.model, frame.outcomes);
        pool.spawn(move || {
            drop(data);
            drop(permit);
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cftuv_session::frame_mesh::Law;
    use cftuv_session::playback::{Seed, StartPlayback};
    use cftuv_tick::{
        admit::PRODUCT_LIFT_LAW,
        domain::{SILHOUETTE_TOPOLOGY, UV_DIRECT_STRIP},
        DomainTickBuffers, EngineSession,
    };
    use std::sync::mpsc::channel;
    use std::time::Duration;

    #[test]
    fn last_owner_defers_one_commit_and_releases_synchronously_when_busy_or_closed() {
        let pool = Arc::new(
            rayon::ThreadPoolBuilder::new()
                .num_threads(1)
                .build()
                .unwrap(),
        );
        let engine = Arc::new(EngineSession::new("test".into(), 1, 0));
        let make = || {
            let origin = Arc::new(DomainTickBuffers {
                outcome: "SOURCE_T_VERTEX".into(),
                ..Default::default()
            });
            let seed = Seed {
                patch: 0,
                id: "test".into(),
                main: None,
                retry: None,
                source: None,
                origin,
            };
            let policy = crate::tick_batch::batch_policy(
                UV_DIRECT_STRIP,
                SILHOUETTE_TOPOLOGY,
                PRODUCT_LIFT_LAW,
                "",
                false,
            );
            let law = Law {
                limit: 4.,
                pivot: 1e-9,
                residual: 1e-9,
                sine: 1e-2,
                node: 1e-6,
                split: true,
                mean: true,
            };
            FrameOwner::new(
                engine
                    .playback(vec![seed], 0.25, 0.02, law, policy, pool.clone())
                    .unwrap(),
            )
        };
        let unmarked = make();
        let frame = make();
        let alias = frame.clone();
        let overflow = make();
        let closed = make();
        let sample = Arc::downgrade(&frame.model.base);
        let outcome = Arc::downgrade(&frame.outcomes[0]);
        let session = Arc::downgrade(frame.session());
        let timeout = Duration::from_secs(5);
        let block_pool = || {
            let (started, waiting) = channel();
            let (resume, blocked) = channel();
            pool.spawn(move || {
                let _ = started.send(());
                let _ = blocked.recv();
            });
            waiting.recv_timeout(timeout).unwrap();
            resume
        };
        let resume = block_pool();
        let uncommitted = Arc::downgrade(&unmarked.model.base);
        drop(unmarked);
        assert!(uncommitted.upgrade().is_none());
        frame.commit_answered();
        drop(frame);
        assert!(!BUSY.load(Ordering::Acquire));
        drop(alias);
        assert!(BUSY.load(Ordering::Acquire));
        assert!(sample.upgrade().is_some() && outcome.upgrade().is_some());
        let other = Arc::downgrade(&overflow.outcomes[0]);
        overflow.commit_answered();
        drop(overflow);
        assert!(other.upgrade().is_none());
        resume.send(()).unwrap();
        let start = std::time::Instant::now();
        while BUSY.load(Ordering::Acquire) {
            assert!(start.elapsed() < timeout);
            std::thread::yield_now();
        }
        assert!(sample.upgrade().is_none() && outcome.upgrade().is_none());
        assert!(!BUSY.load(Ordering::Acquire));
        let _resume = block_pool();
        engine.release();
        closed.commit_answered();
        drop(closed);
        drop(engine);
        assert!(session.upgrade().is_none());
        assert!(!BUSY.load(Ordering::Acquire));
    }
}
