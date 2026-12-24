//! Driving with the handheld remote. It works without Wi-Fi: its data come with the motor state.
//!
//!   left stick       forward, sideways            right stick   turn
//!   up / down        speed 20 to 100 % of the limit, starts at 50 %
//!   R2 held          no obstacle stop
//!   L2 + A           stand up; when it stands: lie down
//!   L2 + X           get up after a fall
//!   L2 + Y           walk back the way it came
//!   L1 + A           jump 10 cm
//!   L2 + Start       after a stop: free the motors and start again, ready to stand up
//!   L2 + B           stop the motors (go1-core does that itself, also when this program hangs)
//!
//! The sticks have priority over the page and end a mission. After a (new) connection they count only when they were
//! in the middle once.

use go1_proto::policy::Phase;
use go1_proto::remote::{Button, Remote};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Order {
    /// Forward, left, turn as parts of the limits; with the obstacle stop.
    Drive([f32; 3], bool),
    Halt,
    Stand,
    LieDown,
    GetUp,
    Jump,
    Return,
    Restart,
}

pub struct Hand { ready: bool, buttons: Option<u16>, driving: bool, pub level: f32 }

impl Default for Hand {
    fn default() -> Hand { Hand { ready: false, buttons: None, driving: false, level: 0.5 } }
}

impl Hand {
    /// One 50 Hz step. `r` None: remote off or out of reach.
    pub fn step(&mut self, r: Option<Remote>, phase: Phase) -> Option<Order> {
        let Some(r) = r else {
            (self.ready, self.buttons) = (false, None);
            return std::mem::take(&mut self.driving).then_some(Order::Halt);
        };
        let before = self.buttons.replace(r.buttons).unwrap_or(u16::MAX); // buttons held at the start do nothing
        let hit = |b: Button| r.pressed(b) && before & b as u16 == 0;
        let on_feet = matches!(phase, Phase::Standing | Phase::Walking);
        if hit(Button::Up) { self.level = (self.level + 0.1).min(1.); }
        if hit(Button::Down) { self.level = (self.level - 0.1).max(0.2); }
        let order = if r.pressed(Button::L2) {
            if hit(Button::A) { match phase { Phase::Passive => Some(Order::Stand), _ if on_feet => Some(Order::LieDown), _ => None } }
            else if hit(Button::X) && phase == Phase::Stopped { Some(Order::GetUp) }
            else if hit(Button::Start) && phase == Phase::Stopped { Some(Order::Restart) }
            else if hit(Button::Y) && on_feet { Some(Order::Return) }
            else { None }
        } else if r.pressed(Button::L1) && hit(Button::A) && phase == Phase::Standing { Some(Order::Jump) } else { None };
        if order.is_some() { self.driving = false; return order; }

        let d = r.drive();
        if d == [0.; 3] {
            self.ready = true;
            return std::mem::take(&mut self.driving).then_some(Order::Halt);
        }
        if !self.ready || !on_feet { return None; }
        self.driving = true;
        Some(Order::Drive(d.map(|v| v * self.level), !r.pressed(Button::R2)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn push(ly: f32, buttons: u16) -> Option<Remote> { Some(Remote { ly, buttons, ..Default::default() }) }
    const L2A: u16 = Button::L2 as u16 | Button::A as u16;

    #[test]
    fn sticks_count_only_after_the_middle() {
        let mut h = Hand::default();
        assert_eq!(h.step(push(1., 0), Phase::Standing), None);
        assert_eq!(h.step(push(0., 0), Phase::Standing), None);
        assert_eq!(h.step(push(1., 0), Phase::Standing), Some(Order::Drive([0.5, 0., 0.], true)));
        assert_eq!(h.step(push(1., Button::R2 as u16), Phase::Walking), Some(Order::Drive([0.5, 0., 0.], false)));
        assert_eq!(h.step(None, Phase::Walking), Some(Order::Halt)); // out of reach: once
        assert_eq!(h.step(None, Phase::Walking), None);
        assert_eq!(h.step(push(1., 0), Phase::Walking), None); // back, with the stick still pushed
    }

    #[test]
    fn letting_go_stops_once_and_leaves_the_page_alone() {
        let mut h = Hand::default();
        h.step(push(0., 0), Phase::Standing);
        h.step(push(0.4, 0), Phase::Standing);
        assert_eq!(h.step(push(0., 0), Phase::Walking), Some(Order::Halt));
        assert_eq!(h.step(push(0., 0), Phase::Walking), None);
        assert_eq!(h.step(push(1., 0), Phase::Passive), None); // sticks never make a lying robot move
    }

    #[test]
    fn a_button_counts_once() {
        let mut h = Hand::default();
        assert_eq!(h.step(push(0., L2A), Phase::Passive), None); // held when it connected
        h.step(push(0., 0), Phase::Passive);
        assert_eq!(h.step(push(0., L2A), Phase::Passive), Some(Order::Stand));
        assert_eq!(h.step(push(0., L2A), Phase::Standing), None);
        h.step(push(0., 0), Phase::Standing);
        assert_eq!(h.step(push(0., L2A), Phase::Standing), Some(Order::LieDown));
        h.step(push(0., 0), Phase::Standing);
        assert_eq!(h.step(push(0., Button::A as u16), Phase::Standing), None); // A alone does nothing
        assert_eq!(h.step(push(0., Button::A as u16 | Button::L1 as u16), Phase::Standing), None); // A was already down
    }

    #[test]
    fn restart_only_after_a_stop() {
        let mut h = Hand::default();
        for (phase, order) in [(Phase::Standing, None), (Phase::Stopped, Some(Order::Restart))] {
            h.step(push(0., 0), phase);
            assert_eq!(h.step(push(0., Button::L2 as u16 | Button::Start as u16), phase), order);
        }
    }

    #[test]
    fn speed_level() {
        let mut h = Hand::default();
        for _ in 0..12 { h.step(push(0., 0), Phase::Standing); h.step(push(0., Button::Up as u16), Phase::Standing); }
        assert!((h.level - 1.).abs() < 1e-5);
        for _ in 0..12 { h.step(push(0., 0), Phase::Standing); h.step(push(0., Button::Down as u16), Phase::Standing); }
        assert!((h.level - 0.2).abs() < 1e-5);
    }
}
