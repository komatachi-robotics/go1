//! Wake phrases on the robot itself: sherpa-onnx keyword spotting through its C interface, version 2.0.4.
//! Loaded at the start, so the other programs do not need the library.

use libloading::{Library, Symbol};
use std::ffi::{c_char, c_void, CStr, CString};
use std::path::Path;
use std::ptr::null;

type P = *const c_char;

/// SherpaOnnxKeywordSpotterConfig with all its parts, in the order of c-api.h.
#[repr(C)]
struct Config {
    sample_rate: i32, feature_dim: i32,
    encoder: P, decoder: P, joiner: P,
    paraformer: [P; 2], zipformer2_ctc: P,
    tokens: P, num_threads: i32, provider: P, debug: i32, model_type: P, modeling_unit: P, bpe_vocab: P, tokens_buf: P, tokens_buf_size: i32,
    nemo_ctc: P, t_one_ctc: P, kaldi: P,
    max_active_paths: i32, num_trailing_blanks: i32, keywords_score: f32, keywords_threshold: f32,
    keywords_file: P, keywords_buf: P, keywords_buf_size: i32,
}

/// The first field of SherpaOnnxKeywordResult.
#[repr(C)]
struct Found { keyword: P }

pub struct Wake { lib: Library, spotter: *const c_void, stream: *const c_void }
// SAFETY: one thread at a time uses it.
unsafe impl Send for Wake {}

impl Wake {
    /// `dir`: libraries, model files and keywords.txt.
    pub fn open(dir: &Path) -> Result<Wake, String> {
        let end = if cfg!(target_os = "macos") { "dylib" } else { "so" };
        let file = |n: &str| CString::new(dir.join(n).to_string_lossy().as_bytes()).unwrap();
        for n in ["encoder.onnx", "decoder.onnx", "joiner.onnx", "tokens.txt", "keywords.txt"] {
            if !dir.join(n).exists() { return Err(format!("{} is missing", dir.join(n).display())); }
        }
        let (enc, dec, join, tok, key) = (file("encoder.onnx"), file("decoder.onnx"), file("joiner.onnx"), file("tokens.txt"), file("keywords.txt"));
        let cpu = CString::new("cpu").unwrap();
        // SAFETY: the layout and the functions are those of c-api.h; all strings live until the call returns.
        unsafe {
            // First, so that the second library finds it without a search path.
            std::mem::forget(Library::new(dir.join(format!("libonnxruntime.{end}"))).map_err(|e| e.to_string())?);
            let lib = Library::new(dir.join(format!("libsherpa-onnx-c-api.{end}"))).map_err(|e| e.to_string())?;
            let c = Config {
                sample_rate: 16000, feature_dim: 80, encoder: enc.as_ptr(), decoder: dec.as_ptr(), joiner: join.as_ptr(), paraformer: [null(); 2], zipformer2_ctc: null(),
                tokens: tok.as_ptr(), num_threads: 1, provider: cpu.as_ptr(), debug: 0, model_type: null(), modeling_unit: null(), bpe_vocab: null(), tokens_buf: null(), tokens_buf_size: 0,
                nemo_ctc: null(), t_one_ctc: null(), kaldi: null(),
                max_active_paths: 4, num_trailing_blanks: 1, keywords_score: 1.5, keywords_threshold: 0.2, keywords_file: key.as_ptr(), keywords_buf: null(), keywords_buf_size: 0,
            };
            let create: Symbol<unsafe extern "C" fn(*const Config) -> *const c_void> = lib.get(b"SherpaOnnxCreateKeywordSpotter").map_err(|e| e.to_string())?;
            let spotter = create(&c);
            if spotter.is_null() { return Err("the wake word model did not load".into()); }
            let stream: Symbol<unsafe extern "C" fn(*const c_void) -> *const c_void> = lib.get(b"SherpaOnnxCreateKeywordStream").map_err(|e| e.to_string())?;
            let stream = stream(spotter);
            Ok(Wake { lib, spotter, stream })
        }
    }

    /// Next piece of sound, 16 kHz, -1 to 1. Returns the label of a phrase from keywords.txt.
    pub fn hear(&mut self, samples: &[f32]) -> Option<String> {
        type Two = unsafe extern "C" fn(*const c_void, *const c_void);
        // SAFETY: both pointers come from the library and live as long as self.
        unsafe {
            let get = |n: &[u8]| -> Symbol<Two> { self.lib.get(n).expect("sherpa-onnx 2.0.4") };
            let accept: Symbol<unsafe extern "C" fn(*const c_void, i32, *const f32, i32)> = self.lib.get(b"SherpaOnnxOnlineStreamAcceptWaveform").expect("sherpa-onnx 2.0.4");
            let ready: Symbol<unsafe extern "C" fn(*const c_void, *const c_void) -> i32> = self.lib.get(b"SherpaOnnxIsKeywordStreamReady").expect("sherpa-onnx 2.0.4");
            let result: Symbol<unsafe extern "C" fn(*const c_void, *const c_void) -> *const Found> = self.lib.get(b"SherpaOnnxGetKeywordResult").expect("sherpa-onnx 2.0.4");
            let free: Symbol<unsafe extern "C" fn(*const Found)> = self.lib.get(b"SherpaOnnxDestroyKeywordResult").expect("sherpa-onnx 2.0.4");
            accept(self.stream, 16000, samples.as_ptr(), samples.len() as i32);
            let mut found = None;
            while ready(self.spotter, self.stream) != 0 {
                get(b"SherpaOnnxDecodeKeywordStream")(self.spotter, self.stream);
                let r = result(self.spotter, self.stream);
                if r.is_null() { continue; }
                if !(*r).keyword.is_null() {
                    let k = CStr::from_ptr((*r).keyword).to_string_lossy().into_owned();
                    if !k.is_empty() { found = Some(k); get(b"SherpaOnnxResetKeywordStream")(self.spotter, self.stream); }
                }
                free(r);
            }
            found
        }
    }
}
