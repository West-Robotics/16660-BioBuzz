#![allow(non_snake_case)]

use std::any::Any;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::ptr;
use std::sync::Once;

use jni::JNIEnv;
use jni::objects::{JByteArray, JClass, JString};
use jni::sys::{jbyteArray, jint, jlong};

use crate::engine::{self, ABI_VERSION};

fn initialize_logger() {
    static INITIALIZE: Once = Once::new();
    INITIALIZE.call_once(|| {
        android_logger::init_once(android_logger::Config::default().with_tag("BioBuzzNative"));
    });
}

fn panic_description(payload: Box<dyn Any + Send>) -> String {
    if let Some(message) = payload.downcast_ref::<&str>() {
        (*message).to_owned()
    } else if let Some(message) = payload.downcast_ref::<String>() {
        message.clone()
    } else {
        "native engine panicked".to_owned()
    }
}

fn throw_illegal_state(env: &mut JNIEnv, message: &str) {
    // A failed JNI call can leave its own exception pending. Clear it so the
    // boundary consistently reports IllegalStateException where possible.
    if env.exception_check().unwrap_or(false) {
        let _ = env.exception_clear();
    }
    let message = message.replace('\0', "\\0");
    let _ = catch_unwind(AssertUnwindSafe(|| {
        let _ = env.throw_new("java/lang/IllegalStateException", message);
    }));
}

fn jni_boundary<T>(
    env: &mut JNIEnv,
    failure: T,
    operation: impl FnOnce(&mut JNIEnv) -> Result<T, String>,
) -> T {
    match catch_unwind(AssertUnwindSafe(|| operation(env))) {
        Ok(Ok(value)) => value,
        Ok(Err(message)) => {
            throw_illegal_state(env, &message);
            failure
        }
        Err(payload) => {
            throw_illegal_state(env, &panic_description(payload));
            failure
        }
    }
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_nativeapi_BioBuzzNative_nativeAbiVersion(
    mut env: JNIEnv,
    _class: JClass,
) -> jint {
    jni_boundary(&mut env, 0, |_env| {
        initialize_logger();
        Ok(ABI_VERSION as jint)
    })
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_nativeapi_BioBuzzNative_nativeCreate(
    mut env: JNIEnv,
    _class: JClass,
    name: JString,
) -> jlong {
    jni_boundary(&mut env, 0, |env| {
        initialize_logger();
        let name: String = env
            .get_string(&name)
            .map_err(|error| format!("could not read OpMode display name: {error}"))?
            .into();
        engine::create(&name)
    })
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_nativeapi_BioBuzzNative_nativeUpdate(
    mut env: JNIEnv,
    _class: JClass,
    handle: jlong,
    input: JByteArray,
) -> jbyteArray {
    jni_boundary(&mut env, ptr::null_mut(), |env| {
        initialize_logger();
        // Copy Java input before taking the registry lock, and allocate the
        // Java output only after engine::update has released that lock.
        let input = env
            .convert_byte_array(&input)
            .map_err(|error| format!("could not read engine input: {error}"))?;
        let output = engine::update(handle, &input)?;
        let output = env
            .byte_array_from_slice(&output)
            .map_err(|error| format!("could not allocate engine output: {error}"))?;
        Ok(output.into_raw())
    })
}

#[allow(clippy::too_many_arguments)]
#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_nativeapi_BioBuzzNative_nativeFrame(
    mut env: JNIEnv,
    _class: JClass,
    handle: jlong,
    camera: JString,
    width: jint,
    height: jint,
    row_stride: jint,
    capture_nanos: jlong,
    rgba: JByteArray,
) {
    jni_boundary(&mut env, (), |env| {
        initialize_logger();
        // Copy both Java values before entering the registry, and do not
        // allocate any Java objects while the engine lock is held.
        let camera: String = env
            .get_string(&camera)
            .map_err(|error| format!("could not read camera name: {error}"))?
            .into();
        let rgba = env
            .convert_byte_array(&rgba)
            .map_err(|error| format!("could not read RGBA frame: {error}"))?;
        engine::frame(
            handle,
            &camera,
            width,
            height,
            row_stride,
            capture_nanos,
            &rgba,
        )
    });
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_nativeapi_BioBuzzNative_nativeDestroy(
    mut env: JNIEnv,
    _class: JClass,
    handle: jlong,
) {
    jni_boundary(&mut env, (), |_env| {
        initialize_logger();
        engine::destroy(handle);
        Ok(())
    });
}
