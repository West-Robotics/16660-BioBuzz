use std::collections::HashMap;
use std::sync::{Mutex, MutexGuard, OnceLock, PoisonError};

/// Version of the opaque, batched-byte interface shared with Java.
pub const ABI_VERSION: u32 = 1;

pub trait Engine: Send {
    fn update(&mut self, input: &[u8]) -> Result<Vec<u8>, String>;

    fn frame(
        &mut self,
        _camera: &str,
        _width: i32,
        _height: i32,
        _row_stride: i32,
        _capture_nanos: i64,
        _rgba: &[u8],
    ) -> Result<(), String> {
        Err("camera frames unsupported".into())
    }
}

pub type EngineFactory = fn(&str) -> Result<Box<dyn Engine>, String>;

pub struct EngineRegistry {
    factory: EngineFactory,
    engines: HashMap<i64, Box<dyn Engine>>,
    next_handle: i64,
}

impl EngineRegistry {
    pub fn new(factory: EngineFactory) -> Self {
        Self {
            factory,
            engines: HashMap::new(),
            next_handle: 1,
        }
    }

    pub fn create(&mut self, name: &str) -> Result<i64, String> {
        // Construct before taking a handle so failed factories do not consume one.
        let engine = (self.factory)(name)?;
        let handle = self.allocate_handle()?;
        self.engines.insert(handle, engine);
        Ok(handle)
    }

    pub fn update(&mut self, handle: i64, input: &[u8]) -> Result<Vec<u8>, String> {
        self.engines
            .get_mut(&handle)
            .ok_or_else(|| format!("unknown or destroyed engine handle {handle}"))?
            .update(input)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn frame(
        &mut self,
        handle: i64,
        camera: &str,
        width: i32,
        height: i32,
        row_stride: i32,
        capture_nanos: i64,
        rgba: &[u8],
    ) -> Result<(), String> {
        self.engines
            .get_mut(&handle)
            .ok_or_else(|| format!("unknown or destroyed engine handle {handle}"))?
            .frame(camera, width, height, row_stride, capture_nanos, rgba)
    }

    pub fn destroy(&mut self, handle: i64) -> bool {
        self.engines.remove(&handle).is_some()
    }

    fn allocate_handle(&mut self) -> Result<i64, String> {
        let first_candidate = self.next_handle;

        loop {
            let candidate = self.next_handle;
            self.next_handle = candidate.checked_add(1).unwrap_or(1);

            if candidate > 0 && !self.engines.contains_key(&candidate) {
                return Ok(candidate);
            }
            if self.next_handle == first_candidate {
                return Err("engine handle space is exhausted".to_owned());
            }
        }
    }
}

impl Default for EngineRegistry {
    fn default() -> Self {
        Self::new(crate::runtime::create_op_mode)
    }
}

pub static ENGINE_REGISTRY: OnceLock<Mutex<EngineRegistry>> = OnceLock::new();

fn lock_unpoisoned(registry: &Mutex<EngineRegistry>) -> MutexGuard<'_, EngineRegistry> {
    registry.lock().unwrap_or_else(PoisonError::into_inner)
}

fn global_registry() -> &'static Mutex<EngineRegistry> {
    ENGINE_REGISTRY.get_or_init(|| Mutex::new(EngineRegistry::default()))
}

pub fn create(name: &str) -> Result<i64, String> {
    lock_unpoisoned(global_registry()).create(name)
}

pub fn update(handle: i64, input: &[u8]) -> Result<Vec<u8>, String> {
    lock_unpoisoned(global_registry()).update(handle, input)
}

pub fn frame(
    handle: i64,
    camera: &str,
    width: i32,
    height: i32,
    row_stride: i32,
    capture_nanos: i64,
    rgba: &[u8],
) -> Result<(), String> {
    lock_unpoisoned(global_registry()).frame(
        handle,
        camera,
        width,
        height,
        row_stride,
        capture_nanos,
        rgba,
    )
}

pub fn destroy(handle: i64) -> bool {
    lock_unpoisoned(global_registry()).destroy(handle)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::panic::{AssertUnwindSafe, catch_unwind};

    struct FakeEngine {
        name: String,
        calls: usize,
    }

    impl Engine for FakeEngine {
        fn update(&mut self, input: &[u8]) -> Result<Vec<u8>, String> {
            assert_ne!(self.name, "panic", "intentional fake engine panic");
            self.calls += 1;

            let mut output = self.name.as_bytes().to_vec();
            output.push(b':');
            output.extend_from_slice(&(self.calls as u32).to_le_bytes());
            output.extend_from_slice(input);
            Ok(output)
        }
    }

    fn fake_factory(name: &str) -> Result<Box<dyn Engine>, String> {
        if name == "missing" {
            return Err(format!("unknown OpMode {name}"));
        }

        Ok(Box::new(FakeEngine {
            name: name.to_owned(),
            calls: 0,
        }))
    }

    #[test]
    fn creates_updates_and_destroys_distinct_engines() {
        let mut registry = EngineRegistry::new(fake_factory);

        let first = registry.create("first").unwrap();
        let second = registry.create("second").unwrap();
        assert_eq!(first, 1);
        assert_eq!(second, 2);

        assert_eq!(
            registry.update(first, &[7, 8]).unwrap(),
            [b"first:".as_slice(), &1_u32.to_le_bytes(), &[7, 8]].concat()
        );
        assert_eq!(
            registry.update(first, &[]).unwrap(),
            [b"first:".as_slice(), &2_u32.to_le_bytes(), &[]].concat()
        );
        assert_eq!(
            registry.update(second, &[9]).unwrap(),
            [b"second:".as_slice(), &1_u32.to_le_bytes(), &[9]].concat()
        );

        assert!(registry.destroy(first));
        assert!(!registry.destroy(first));
        assert!(registry.update(first, &[]).is_err());
        assert_eq!(registry.update(second, &[9]).unwrap().last(), Some(&9));
    }

    #[test]
    fn rejects_factory_errors_and_missing_handles() {
        let mut registry = EngineRegistry::new(fake_factory);

        assert_eq!(
            registry.create("missing").unwrap_err(),
            "unknown OpMode missing"
        );
        assert_eq!(registry.create("valid").unwrap(), 1);
        for handle in [i64::MIN, -1, 0, 2, i64::MAX] {
            assert!(registry.update(handle, &[]).is_err());
            assert!(!registry.destroy(handle));
        }
    }

    #[test]
    fn forwards_camera_frames_and_rejects_missing_handles() {
        let mut registry = EngineRegistry::new(fake_factory);
        let handle = registry.create("fake").unwrap();

        assert_eq!(
            registry
                .frame(handle, "camera", 2, 1, 8, 123, &[1, 2, 3, 4, 5, 6, 7, 8])
                .unwrap_err(),
            "camera frames unsupported"
        );
        assert!(registry.update(handle, &[]).is_ok());
        assert!(registry.frame(0, "camera", 0, 0, 0, 0, &[]).is_err());
        assert!(registry.destroy(handle));
        assert!(registry.frame(handle, "camera", 0, 0, 0, 0, &[]).is_err());
    }

    #[test]
    fn wraps_at_i64_max_without_using_zero_or_live_handles() {
        let mut registry = EngineRegistry::new(fake_factory);
        let first = registry.create("first").unwrap();
        assert_eq!(first, 1);

        registry.next_handle = i64::MAX;
        let maximum = registry.create("maximum").unwrap();
        assert_eq!(maximum, i64::MAX);

        let next = registry.create("next").unwrap();
        assert_eq!(next, 2);
        assert!(registry.update(first, &[]).is_ok());
        assert!(registry.update(maximum, &[]).is_ok());
        assert!(registry.update(next, &[]).is_ok());
    }

    #[test]
    fn recovers_registry_after_engine_panic_poisons_mutex() {
        let registry = Mutex::new(EngineRegistry::new(fake_factory));
        let handle = lock_unpoisoned(&registry).create("panic").unwrap();

        let result = catch_unwind(AssertUnwindSafe(|| {
            let _ = lock_unpoisoned(&registry).update(handle, &[1, 2, 3]);
        }));
        assert!(result.is_err());
        assert!(lock_unpoisoned(&registry).destroy(handle));

        let replacement = lock_unpoisoned(&registry).create("replacement").unwrap();
        assert_eq!(
            lock_unpoisoned(&registry)
                .update(replacement, &[4])
                .unwrap()
                .last(),
            Some(&4)
        );
    }
}
