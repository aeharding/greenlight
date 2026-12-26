// SPDX-License-Identifier: GPL-3.0-or-later
//! Live USB FM arbitration. The UI can lead the hardware while scrolling.
//! Keep the last accepted request until the HAL accepts a replacement.
//! Only observed tuner transitions can change phone audio ownership.

use super::{AudioSource, GuestSubsystems, KodoEngine, MzdAudioStream, Screen};
use greenlight_carplay::Entity;
use mzd_protocol::{AckStatus, HalAck, HalCommand, RadioBand};

const ACK_TIMEOUT_MS: u64 = 1_000;
// Allow the driver's bounded route retries plus one tuner status cycle.
const CONFIRM_TIMEOUT_MS: u64 = 6_500;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Request {
    Tune(u32),
    Seek(bool),
    Media { carplay: bool },
}

impl Request {
    pub(super) fn command(self) -> HalCommand {
        match self {
            Self::Tune(freq_khz) => HalCommand::TuneRadio {
                band: RadioBand::Fm,
                freq_khz,
            },
            Self::Seek(up) => HalCommand::SeekRadio { up },
            Self::Media { .. } => HalCommand::SetAudioFocus {
                stream: MzdAudioStream::Media,
                active: true,
            },
        }
    }
}

struct Pending {
    id: u32,
    request: Request,
    deadline_ms: u64,
}

#[derive(Default)]
pub(super) struct NativeFm {
    // At most one unacknowledged request. New detents replace the queued target.
    queued: Option<Request>,
    sent: Option<Pending>,
    accepted: Option<Pending>,
    confirmed: Option<u32>,
    fm_visible: bool,
    // USB can replace FM while the accessory still owns the same phone session.
    phone_yielded: bool,
    handoff: Option<Entity>,
    expected_owner: Option<(Entity, u64)>,
    retry_at_ms: Option<u64>,
}

impl NativeFm {
    pub(super) fn reset_hal(&mut self) {
        *self = Self {
            phone_yielded: self.phone_yielded,
            ..Self::default()
        };
    }

    fn leaving_fm(&self) -> bool {
        matches!(self.queued, Some(Request::Media { .. }))
            || matches!(
                self.sent.as_ref().map(|p| p.request),
                Some(Request::Media { .. })
            )
    }

    fn notice(engine: &mut KodoEngine, message: &str, secs: f32) {
        let frame = engine.frame();
        if frame.awake && frame.screen != Screen::Reverse {
            engine.set_status_notice_for(message, secs);
        }
    }

    fn select(&mut self, request: Request) {
        if matches!(request, Request::Media { .. }) || self.handoff == Some(Entity::Controller) {
            self.handoff = None;
        }
        self.expected_owner = None;
        self.queued = Some(request);
        self.retry_at_ms = None;
    }

    pub(super) fn seek(&mut self, up: bool, engine: &mut KodoEngine) {
        if self.confirmed.is_some()
            && self.accepted.is_none()
            && self.sent.is_none()
            && self.queued.is_none()
        {
            self.select(Request::Seek(up));
        } else {
            Self::notice(engine, "Wait for FM reception", 2.0);
        }
    }

    pub(super) fn complete_without_tuner(&mut self) {
        if let Some(Request::Media { carplay }) = self.queued.take() {
            self.confirmed = None;
            self.accepted = None;
            self.retry_at_ms = None;
            if self.sent.is_none() {
                self.handoff = carplay.then_some(Entity::Controller);
            }
        }
    }

    pub(super) fn dispatched(&mut self, id: Option<u32>, now_ms: u64, engine: &mut KodoEngine) {
        let Some(request) = self.queued.take() else {
            return;
        };
        if let Some(id) = id {
            self.sent = Some(Pending {
                id,
                request,
                deadline_ms: now_ms.saturating_add(ACK_TIMEOUT_MS),
            });
        } else {
            self.failed(request, now_ms, engine, "FM control unavailable");
        }
    }

    fn failed(&mut self, request: Request, now_ms: u64, engine: &mut KodoEngine, message: &str) {
        // Retry an interrupted return once. Never replay a seek or supersede a newer intent.
        let idle = self.queued.is_none() && self.sent.is_none();
        if idle && matches!(request, Request::Media { .. }) && self.retry_at_ms.is_none() {
            self.queued = Some(request);
            self.retry_at_ms = Some(now_ms.saturating_add(500));
        } else if idle && let Some(previous) = self.confirmed {
            engine.set_tuned_freq_silent(previous);
        }
        Self::notice(engine, message, 3.0);
    }

    pub(super) fn on_ack(&mut self, id: u32, ack: &HalAck, now_ms: u64, engine: &mut KodoEngine) {
        let Some(mut pending) = self.sent.take_if(|p| p.id == id) else {
            return;
        };
        if ack.status != AckStatus::Ok {
            self.failed(pending.request, now_ms, engine, "Audio source unavailable");
        } else if ack.persisted {
            // Legacy kits echo software-only tunes with persisted=true.
            self.failed(
                pending.request,
                now_ms,
                engine,
                "FM requires a newer driver",
            );
        } else {
            pending.deadline_ms = now_ms.saturating_add(CONFIRM_TIMEOUT_MS);
            self.accepted = Some(pending);
        }
    }

    /// Zero is idle/unknown. It confirms a return only after an accepted media request.
    pub(super) fn on_station(&mut self, khz: u32, engine: &mut KodoEngine) -> bool {
        if khz == 0 {
            let previous = self.confirmed.take();
            match self.accepted.take().map(|p| p.request) {
                Some(Request::Media { carplay }) => {
                    if self.queued.is_none() && self.sent.is_none() {
                        self.handoff = carplay.then_some(Entity::Controller);
                    }
                }
                request if previous.is_some() || request.is_some() => {
                    // This is a loss of FM, not confirmation of a CMU route.
                    // Wait for our own Media request to complete before yielding.
                    self.handoff = None;
                    if self.phone_yielded && self.queued.is_none() && self.sent.is_none() {
                        self.select(Request::Media {
                            carplay: engine.frame().audio_source != AudioSource::Usb,
                        });
                    }
                    Self::notice(engine, "FM signal unconfirmed", 3.0);
                }
                _ => {}
            }
            engine.clear_live_rds();
            return false;
        }
        if let Some(pending) = &self.accepted {
            match pending.request {
                Request::Media { .. } => return false,
                Request::Tune(target) if target != khz => return false,
                Request::Seek(_) if self.confirmed == Some(khz) => return false,
                _ => {}
            }
            self.accepted = None;
            if !self.leaving_fm() && !self.phone_yielded {
                self.handoff = Some(Entity::Accessory);
            }
            self.confirmed = Some(khz);
        } else if self.confirmed != Some(khz) {
            // Unsolicited metadata and legacy acknowledgments cannot acquire audio.
            return false;
        }
        self.sent.is_none() && self.queued.is_none()
    }

    pub(super) fn update(
        &mut self,
        engine: &mut KodoEngine,
        subsys: &mut GuestSubsystems,
        selection: Option<AudioSource>,
        frequency: Option<u32>,
        now_ms: u64,
    ) -> Option<Request> {
        let phone = subsys.take_carplay_media_request();
        let frame = engine.frame();
        let visible = frame.screen == Screen::Fm && frame.audio_source == AudioSource::Fm;
        let entering = visible && !self.fm_visible;
        if frame.screen != Screen::Reverse && !subsys.carplay_focus().is_borrowed_by_controller() {
            self.fm_visible = visible;
        }
        let current = self
            .queued
            .or_else(|| self.sent.as_ref().map(|p| p.request))
            .or_else(|| self.accepted.as_ref().map(|p| p.request));
        let busy = self.confirmed.is_some() || current.is_some();
        let reenter = entering && (!busy || matches!(current, Some(Request::Media { .. })));
        if frequency.is_some() || selection == Some(AudioSource::Fm) || reenter {
            let khz = frequency.unwrap_or_else(|| (frame.tuned_freq * 1000.0).round() as u32);
            self.select(Request::Tune(khz));
        } else if selection == Some(AudioSource::Usb) || phone {
            let carplay = selection != Some(AudioSource::Usb);
            if busy || self.phone_yielded {
                self.select(Request::Media { carplay });
            }
        }

        if let Some(p) = self.sent.take_if(|p| now_ms >= p.deadline_ms) {
            gl_warn!("FM_CONFIRM_TIMEOUT id={} request={:?}", p.id, p.request);
            self.failed(p.request, now_ms, engine, "Audio change unconfirmed");
        }
        if let Some(p) = self.accepted.take_if(|p| now_ms >= p.deadline_ms)
            && self.sent.is_none()
            && self.queued.is_none()
        {
            gl_warn!("FM_CONFIRM_TIMEOUT id={} request={:?}", p.id, p.request);
            self.failed(p.request, now_ms, engine, "Audio change unconfirmed");
        }

        if !subsys.modes.carplay_connected() {
            self.handoff = None;
            self.expected_owner = None;
            self.phone_yielded = false;
        }
        if !engine.frame().awake
            || engine.frame().screen == Screen::Reverse
            || !subsys.can_switch_main_audio()
        {
            return None;
        }
        if self.sent.is_none()
            && self.queued.is_none()
            && self.accepted.is_none()
            && let Some(owner) = self.handoff.take()
        {
            subsys.request_main_audio(owner, now_ms);
            self.phone_yielded = owner == Entity::Accessory;
            self.expected_owner = Some((owner, now_ms.saturating_add(3_000)));
        }
        if let Some((owner, deadline)) = self.expected_owner {
            if owner == subsys.modes.main_audio_permanent_owner() {
                self.expected_owner = None;
            } else if now_ms >= deadline {
                self.expected_owner = None;
                gl_warn!("FM_MAIN_AUDIO_UNCONFIRMED expected={owner:?}");
                Self::notice(engine, "CarPlay audio change unconfirmed", 3.0);
            }
        }
        if self.sent.is_some() || self.retry_at_ms.is_some_and(|at| now_ms < at) {
            return None;
        }
        self.queued
    }
}
