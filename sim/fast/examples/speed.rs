//! Policy ticks per second: speed <scene.xml> [robots] [threads] [seconds]
use go1_fast_sim::*;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let get = |i: usize, d: usize| a.get(i).map_or(d, |s| s.parse().unwrap());
    let (n, th, secs) = (get(2, 256), get(3, 8), get(4, 4));
    let cfg = Config { random: 1., speed: 1.5, fixed: 0, cmd: [0.; CMD], task: 0, help: 0. };
    let s = open(&a[1], n, th, 1, cfg).unwrap();
    let (mut obs, mut pv, mut last) = (vec![0f32; n * OBS], vec![0f32; n * PRIV], vec![0f32; n * PRIV]);
    let (mut rew, mut done, mut terms, act) = (vec![0f32; n], vec![0u8; n], vec![0f32; n * TERMS], vec![0f32; n * ACT]);
    unsafe { go1_reset(s, obs.as_mut_ptr(), pv.as_mut_ptr()) };
    let (t, mut k, mut falls) = (std::time::Instant::now(), 0usize, 0usize);
    while t.elapsed().as_secs() < secs as u64 {
        unsafe { go1_step(s, act.as_ptr(), obs.as_mut_ptr(), pv.as_mut_ptr(), last.as_mut_ptr(), rew.as_mut_ptr(), done.as_mut_ptr(), terms.as_mut_ptr()) };
        k += n;
        falls += done.iter().filter(|d| **d == 1).count();
    }
    println!("{n} robots, {th} threads: {:.0} ticks/s, {falls} falls, finite {}", k as f64 / t.elapsed().as_secs_f64(), obs.iter().all(|x| x.is_finite()));
    unsafe { go1_free(s) };
}
