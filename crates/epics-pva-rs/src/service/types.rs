//! Argument / response / error types for [`super::PvaService`].

use crate::nt::NTScalar;
use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, convert};

/// Errors a service method can surface. The framework converts
/// these into PVA `Status::Error` responses.
#[derive(Debug, Clone, thiserror::Error)]
pub enum ServiceError {
    /// Caller didn't provide a required argument.
    #[error("missing argument '{0}'")]
    MissingArg(String),
    /// Argument was provided but couldn't be coerced to the
    /// expected Rust type.
    #[error("wrong type for argument '{0}': {1}")]
    WrongArgType(String, String),
    /// Method-specific failure (business logic error). Free-form
    /// string; the framework forwards as the PVA error message.
    #[error("{0}")]
    Method(String),
}

impl From<String> for ServiceError {
    fn from(s: String) -> Self {
        ServiceError::Method(s)
    }
}

impl From<&str> for ServiceError {
    fn from(s: &str) -> Self {
        ServiceError::Method(s.to_string())
    }
}

/// One argument deserializable from a [`PvField`]. Every type the
/// `#[pva_service]` macro accepts as a method parameter must
/// implement this. Built-in impls cover the PVA scalar set, and convert
/// between its types as pvxs `Value::as<T>()` does, so the strings `pvxcall
/// name=value` sends reach a numeric or `bool` (`"true"`/`"false"`)
/// parameter. Unlike pvxs, an integer parameter refuses a value it cannot
/// hold rather than cut it. Users can implement it on their own types.
pub trait ServiceArg: Sized {
    fn from_pv_field(field: &PvField) -> Result<Self, String>;
}

/// The scalar an argument holds, through a selected union or `any`.
fn scalar_arg(field: &PvField) -> Result<&ScalarValue, String> {
    match field {
        PvField::Scalar(v) => Ok(v),
        PvField::Variant(v) => scalar_arg(&v.value),
        PvField::Union { value, .. } => scalar_arg(value),
        other => Err(format!("expected scalar, got {other:?}")),
    }
}

/// `v` as an integer, `None` when it is not one. A string is read as pvxs
/// `parseTo` reads it, and a `-1` for an unsigned is out of range, not wrapped.
fn integer_arg(v: &ScalarValue) -> Option<i128> {
    let real = |v: f64| (v.fract() == 0.0).then_some(v as i128);
    match v {
        ScalarValue::Boolean(v) => Some(i128::from(*v)),
        ScalarValue::Byte(v) => Some(i128::from(*v)),
        ScalarValue::Short(v) => Some(i128::from(*v)),
        ScalarValue::Int(v) => Some(i128::from(*v)),
        ScalarValue::Long(v) => Some(i128::from(*v)),
        ScalarValue::UByte(v) => Some(i128::from(*v)),
        ScalarValue::UShort(v) => Some(i128::from(*v)),
        ScalarValue::UInt(v) => Some(i128::from(*v)),
        ScalarValue::ULong(v) => Some(i128::from(*v)),
        ScalarValue::Float(v) => real(f64::from(*v)),
        ScalarValue::Double(v) => real(*v),
        ScalarValue::String(s) => {
            let s = s.as_str_lossy();
            convert::parse_to_i64(&s)
                .map(i128::from)
                .or_else(|_| convert::parse_to_u64(&s).map(i128::from))
                .ok()
        }
    }
}

fn real_arg(v: &ScalarValue) -> Option<f64> {
    match v {
        ScalarValue::Float(v) => Some(f64::from(*v)),
        ScalarValue::Double(v) => Some(*v),
        ScalarValue::String(s) => convert::parse_to_f64(&s.as_str_lossy()).ok(),
        integer => integer_arg(integer).map(|v| v as f64),
    }
}

fn convert_arg<T>(
    field: &PvField,
    convert: impl FnOnce(&ScalarValue) -> Option<T>,
) -> Result<T, String> {
    let v = scalar_arg(field)?;
    convert(v).ok_or_else(|| format!("expected {}, got {v:?}", std::any::type_name::<T>()))
}

macro_rules! impl_arg_integer {
    ($($t:ty)*) => {$(
        impl ServiceArg for $t {
            fn from_pv_field(field: &PvField) -> Result<Self, String> {
                convert_arg(field, |v| integer_arg(v)?.try_into().ok())
            }
        }
    )*};
}

impl_arg_integer!(i64 i32 i16 i8 u64 u32 u16 u8);

impl ServiceArg for f64 {
    fn from_pv_field(field: &PvField) -> Result<Self, String> {
        convert_arg(field, real_arg)
    }
}

impl ServiceArg for f32 {
    fn from_pv_field(field: &PvField) -> Result<Self, String> {
        convert_arg(field, |v| real_arg(v).map(|v| v as f32))
    }
}

impl ServiceArg for bool {
    fn from_pv_field(field: &PvField) -> Result<Self, String> {
        convert::as_bool(field).map_err(|e| e.to_string())
    }
}

impl ServiceArg for String {
    fn from_pv_field(field: &PvField) -> Result<Self, String> {
        convert::as_string(field).map_err(|e| e.to_string())
    }
}

/// Typed RPC response. Emitted by the framework after the user's
/// method returns its `T: IntoServiceResponse` value.
pub struct ServiceResponse {
    pub descriptor: FieldDesc,
    pub value: PvField,
}

/// Convert a method's return type into a [`ServiceResponse`]. The
/// `#[pva_service]` macro inserts a call to this on every method's
/// return.
pub trait IntoServiceResponse {
    fn into_service_response(self) -> ServiceResponse;
}

// Scalars become NTScalar-shaped wrappers.
macro_rules! impl_resp_scalar {
    ($t:ty, $st:ident, $sv:ident) => {
        impl IntoServiceResponse for $t {
            fn into_service_response(self) -> ServiceResponse {
                // Route through the shared NTScalar builder so the RPC
                // response carries value + alarm + timeStamp by
                // construction (pvxs nt.cpp:44-53), not a value-only
                // truncated NTScalar that claims the normative id while
                // omitting the mandatory metadata.
                let builder = NTScalar::new(ScalarType::$st);
                let descriptor = builder.build();
                let mut value = builder.create();
                if let PvField::Structure(s) = &mut value {
                    s.set("value", PvField::Scalar(ScalarValue::$sv(self)));
                }
                ServiceResponse { descriptor, value }
            }
        }
    };
}

impl_resp_scalar!(f64, Double, Double);
impl_resp_scalar!(f32, Float, Float);
impl_resp_scalar!(i64, Long, Long);
impl_resp_scalar!(i32, Int, Int);
impl_resp_scalar!(i16, Short, Short);
impl_resp_scalar!(i8, Byte, Byte);
impl_resp_scalar!(u64, ULong, ULong);
impl_resp_scalar!(u32, UInt, UInt);
impl_resp_scalar!(u16, UShort, UShort);
impl_resp_scalar!(u8, UByte, UByte);
impl_resp_scalar!(bool, Boolean, Boolean);

impl IntoServiceResponse for String {
    fn into_service_response(self) -> ServiceResponse {
        // Same NTScalar baseline as the numeric scalars: value + alarm +
        // timeStamp present by construction (pvxs nt.cpp:44-53).
        let builder = NTScalar::new(ScalarType::String);
        let descriptor = builder.build();
        let mut value = builder.create();
        if let PvField::Structure(s) = &mut value {
            s.set("value", PvField::Scalar(ScalarValue::String(self.into())));
        }
        ServiceResponse { descriptor, value }
    }
}

/// Standard "operation outcome" response. Use as the return type
/// when your service's success path doesn't need to carry data.
#[derive(Debug, Clone)]
pub struct Status {
    pub ok: bool,
    pub message: String,
}

impl Status {
    pub fn ok() -> Self {
        Self {
            ok: true,
            message: String::new(),
        }
    }
    pub fn error(msg: impl Into<String>) -> Self {
        Self {
            ok: false,
            message: msg.into(),
        }
    }
}

impl IntoServiceResponse for Status {
    fn into_service_response(self) -> ServiceResponse {
        let mut s = PvStructure::new("epics:nt/NTRPCStatus:1.0");
        s.fields
            .push(("ok".into(), PvField::Scalar(ScalarValue::Boolean(self.ok))));
        s.fields.push((
            "message".into(),
            PvField::Scalar(ScalarValue::String(self.message.into())),
        ));
        ServiceResponse {
            descriptor: FieldDesc::Structure {
                struct_id: "epics:nt/NTRPCStatus:1.0".into(),
                fields: vec![
                    ("ok".into(), FieldDesc::Scalar(ScalarType::Boolean)),
                    ("message".into(), FieldDesc::Scalar(ScalarType::String)),
                ]
                .into(),
            },
            value: PvField::Structure(s),
        }
    }
}

// NOTE: there is deliberately no `IntoServiceResponse for Result<T, E>`.
// A `ServiceResponse` is a *success* payload, so converting a method's
// `Err` through it could only ever produce a success-shaped reply
// (an NTRPCStatus with `ok=false`) — exactly the bug where a failed
// RPC looked successful to the client. The `Result` arm lives on the
// separate [`IntoServiceOutcome`] trait below, which routes `Err` to an
// RPC operation error instead of a success payload.

/// Terminal conversion the `#[pva_service]` macro inserts on every
/// method's return value: it produces the dispatch outcome
/// (`Ok(success)` or `Err(operation-error)`) for both a plain
/// `T: IntoServiceResponse` and a `Result<T, E>`.
///
/// Routing `Result` through the type system here — rather than the
/// macro syntactically testing whether the return type spells `Result`
/// — is what makes a method whose return is a *type alias*
/// (`type RpcResult<T> = Result<T, String>`, `anyhow::Result<T>`, …)
/// behave identically to a literal `Result`: a proc-macro cannot
/// resolve an alias, but the compiler resolves it before selecting the
/// impl. A plain success value hits the blanket impl; a `Result` hits
/// the `Result` impl, whose `Err` becomes [`ServiceError::Method`] (a
/// wire `Status::error` / RPC operation error, matching pvxs
/// `op->error(...)`, `sharedpv.cpp:162-180`). An app that wants an
/// explicit non-error status payload returns `Ok(Status::error(...))`.
pub trait IntoServiceOutcome {
    fn into_service_outcome(self) -> Result<ServiceResponse, ServiceError>;
}

// Plain success value. `Result<T, E>` never reaches this impl: it does
// not implement `IntoServiceResponse` (see the NOTE above), so the two
// impls do not overlap.
impl<T: IntoServiceResponse> IntoServiceOutcome for T {
    fn into_service_outcome(self) -> Result<ServiceResponse, ServiceError> {
        Ok(self.into_service_response())
    }
}

// `Result`-returning method: `Ok(T)` is the success response, `Err(E)`
// is an RPC operation error rather than a success-shaped payload.
impl<T: IntoServiceResponse, E: std::fmt::Display> IntoServiceOutcome for Result<T, E> {
    fn into_service_outcome(self) -> Result<ServiceResponse, ServiceError> {
        match self {
            Ok(v) => Ok(v.into_service_response()),
            Err(e) => Err(ServiceError::Method(e.to_string())),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pvdata::value_matches_descriptor;

    fn arg<T: ServiceArg>(v: ScalarValue) -> Result<T, String> {
        T::from_pv_field(&PvField::Scalar(v))
    }

    fn text<T: ServiceArg>(v: &str) -> Result<T, String> {
        arg(ScalarValue::String(v.into()))
    }

    #[test]
    fn a_string_converts_to_the_parameter_type() {
        assert_eq!(text::<f64>("1.5"), Ok(1.5));
        assert_eq!(text::<f32>("-2e3 "), Ok(-2000.0));
        assert_eq!(text::<i32>("-7"), Ok(-7));
        assert_eq!(text::<u16>("0x10"), Ok(16));
        assert_eq!(text::<u64>("18446744073709551615"), Ok(u64::MAX));
        assert_eq!(text::<bool>("true"), Ok(true));
        assert_eq!(text::<bool>("false"), Ok(false));
        assert_eq!(text::<String>("1"), Ok("1".into()));

        for refused in ["", "x", "1 x", "1.5"] {
            assert!(text::<i64>(refused).is_err(), "{refused:?}");
        }
        for refused in ["", "x", "1.5 m"] {
            assert!(text::<f64>(refused).is_err(), "{refused:?}");
        }
        for refused in ["", "1", "True"] {
            assert!(text::<bool>(refused).is_err(), "{refused:?}");
        }
    }

    #[test]
    fn an_integer_parameter_takes_only_what_it_holds() {
        assert_eq!(text::<i8>("127"), Ok(127));
        assert!(text::<i8>("128").is_err());
        assert_eq!(text::<u64>("0"), Ok(0));
        assert!(text::<u64>("-1").is_err());
        assert_eq!(arg::<u32>(ScalarValue::Long(4294967295)), Ok(u32::MAX));
        assert!(arg::<u32>(ScalarValue::Long(4294967296)).is_err());
        assert!(arg::<u32>(ScalarValue::Int(-1)).is_err());
        assert_eq!(arg::<i64>(ScalarValue::Double(5.0)), Ok(5));
        for refused in [5.5, 1e30, f64::NAN, f64::INFINITY] {
            assert!(
                arg::<i64>(ScalarValue::Double(refused)).is_err(),
                "{refused}"
            );
        }
    }

    #[test]
    fn a_number_converts_to_every_parameter_type() {
        assert_eq!(arg::<f64>(ScalarValue::UInt(3)), Ok(3.0));
        assert_eq!(arg::<f32>(ScalarValue::Long(3)), Ok(3.0));
        assert_eq!(arg::<i16>(ScalarValue::Long(3)), Ok(3));
        assert_eq!(arg::<bool>(ScalarValue::Long(1)), Ok(true));
        assert_eq!(arg::<String>(ScalarValue::Long(3)), Ok("3".into()));
    }

    #[test]
    fn a_union_argument_is_its_selected_member() {
        let union = |selector, value| PvField::Union {
            selector,
            variant_name: String::new(),
            value: Box::new(value),
        };
        let one = PvField::Scalar(ScalarValue::String("1".into()));
        assert_eq!(i32::from_pv_field(&union(0, one)), Ok(1));
        assert!(i32::from_pv_field(&union(-1, PvField::Null)).is_err());
    }

    #[test]
    fn a_default_stands_in_only_for_an_absent_argument() {
        let mut request = PvStructure::new("");
        for (name, value) in [("good", "2"), ("bad", "x")] {
            let value = PvField::Scalar(ScalarValue::String(value.into()));
            request.fields.push((name.into(), value));
        }
        let args = crate::service::Args::from_pv_field(&PvField::Structure(request));
        assert_eq!(args.get_named_or("absent", 1.0).unwrap(), 1.0);
        assert_eq!(args.get_named_or("good", 1.0).unwrap(), 2.0);
        assert!(matches!(
            args.get_named_or("bad", 1.0),
            Err(ServiceError::WrongArgType(name, _)) if name == "bad"
        ));
        assert!(matches!(
            args.get_named::<f64>("absent"),
            Err(ServiceError::MissingArg(name)) if name == "absent"
        ));
    }

    fn member_names(d: &FieldDesc) -> Vec<&str> {
        match d {
            FieldDesc::Structure { fields, .. } => fields.iter().map(|(n, _)| n.as_str()).collect(),
            _ => Vec::new(),
        }
    }

    /// A scalar `#[pva_service]` return must produce the full NTScalar
    /// baseline (value + alarm + timeStamp), identical to the dedicated
    /// builder — not a value-only truncated NTScalar.
    #[test]
    fn scalar_response_is_full_ntscalar() {
        let r = 1.5_f64.into_service_response();
        assert_eq!(r.descriptor, NTScalar::new(ScalarType::Double).build());
        assert_eq!(
            member_names(&r.descriptor),
            vec!["value", "alarm", "timeStamp"]
        );
        // the value body is internally consistent with its descriptor.
        assert!(value_matches_descriptor(&r.value, &r.descriptor).is_ok());

        let r = 7_i32.into_service_response();
        assert_eq!(r.descriptor, NTScalar::new(ScalarType::Int).build());
        assert!(value_matches_descriptor(&r.value, &r.descriptor).is_ok());

        let r = true.into_service_response();
        assert_eq!(r.descriptor, NTScalar::new(ScalarType::Boolean).build());
        assert!(value_matches_descriptor(&r.value, &r.descriptor).is_ok());
    }

    /// The `String` return shares the same full NTScalar baseline and
    /// carries the real value plus alarm/timeStamp.
    #[test]
    fn string_response_is_full_ntscalar() {
        let r = "hi".to_string().into_service_response();
        assert_eq!(r.descriptor, NTScalar::new(ScalarType::String).build());
        assert_eq!(
            member_names(&r.descriptor),
            vec!["value", "alarm", "timeStamp"]
        );
        if let PvField::Structure(s) = &r.value {
            assert!(matches!(
                s.get_field("value"),
                Some(PvField::Scalar(ScalarValue::String(v))) if v == "hi"
            ));
            assert!(s.get_field("alarm").is_some(), "alarm present");
            assert!(s.get_field("timeStamp").is_some(), "timeStamp present");
        } else {
            panic!("response value must be a structure");
        }
        assert!(value_matches_descriptor(&r.value, &r.descriptor).is_ok());
    }
}
