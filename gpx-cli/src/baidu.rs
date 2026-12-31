//! Baidu Maps geoconv client. BD-09 conversions go through this service.
//!
//! Baidu does not convert any coordinate system to GPS/WGS84. A BD-09 → WGS84 conversion
//! therefore asks Baidu for GCJ-02 and finishes with the local iterative inverse.

use std::time::Duration;

use serde::Deserialize;

use crate::config::Config;
use crate::types::{CliError, CliResult};

/// Maximum coordinates Baidu accepts in one geoconv request.
pub const GEOCONV_BATCH: usize = 100;

/// geoconv v2 `model` values used by `crs`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeoconvModel {
    /// GCJ-02 (Amap/Tencent) → BD-09.
    Gcj02ToBd09 = 1,
    /// WGS84/GPS → BD-09.
    Wgs84ToBd09 = 2,
    /// BD-09 → GCJ-02 (Amap/Tencent).
    Bd09ToGcj02 = 5,
}

#[derive(Debug, Deserialize)]
struct GeoconvResponse {
    status: i32,
    #[serde(default)]
    result: Vec<GeoconvPoint>,
    #[serde(default)]
    message: Option<String>,
}

#[derive(Debug, Deserialize)]
struct GeoconvPoint {
    x: f64,
    y: f64,
}

/// Removes `ak` query values and the raw secret from an error string.
fn redact_ak(message: &str, ak: &str) -> String {
    let mut out = String::with_capacity(message.len());
    let mut rest = message;
    while let Some(idx) = rest.find("ak=") {
        out.push_str(&rest[..idx]);
        out.push_str("ak=***");
        rest = &rest[idx + 3..];
        let end = rest.find(['&', ')', ' ', '"', '\'']).unwrap_or(rest.len());
        rest = &rest[end..];
    }
    out.push_str(rest);
    if !ak.is_empty() {
        out = out.replace(ak, "***");
    }
    out
}

fn network_error(prefix: &str, detail: impl std::fmt::Display, ak: &str) -> CliError {
    CliError::Network(redact_ak(&format!("{prefix}: {detail}"), ak))
}

/// Converts `points` (`lng`, `lat`) with Baidu geoconv, preserving order.
pub fn geoconv(
    config: &Config,
    points: &[(f64, f64)],
    model: GeoconvModel,
) -> CliResult<Vec<(f64, f64)>> {
    let ak = config
        .baidu_ak
        .as_deref()
        .map(str::trim)
        .filter(|ak| !ak.is_empty())
        .ok_or_else(|| {
            CliError::InvalidInput(
                "BD-09 conversion needs a Baidu AK in config baidu_ak or GPX_CLI_BAIDU_AK"
                    .to_owned(),
            )
        })?;

    if points.is_empty() {
        return Ok(Vec::new());
    }

    let client = reqwest::blocking::Client::builder()
        .timeout(Duration::from_secs(config.http_timeout_secs))
        .user_agent(&config.user_agent)
        .build()
        .map_err(|e| CliError::Network(format!("failed to build HTTP client: {e}")))?;

    let mut out = Vec::with_capacity(points.len());
    for chunk in points.chunks(GEOCONV_BATCH) {
        out.extend(geoconv_chunk(&client, config, ak, chunk, model)?);
    }
    Ok(out)
}

fn geoconv_chunk(
    client: &reqwest::blocking::Client,
    config: &Config,
    ak: &str,
    chunk: &[(f64, f64)],
    model: GeoconvModel,
) -> CliResult<Vec<(f64, f64)>> {
    let coords = chunk
        .iter()
        .map(|(lng, lat)| format!("{lng},{lat}"))
        .collect::<Vec<_>>()
        .join(";");
    let model_s = (model as u8).to_string();
    let response = client
        .get(&config.baidu_geoconv_url)
        .query(&[
            ("coords", coords.as_str()),
            ("model", model_s.as_str()),
            ("ak", ak),
            ("output", "json"),
        ])
        .send()
        .map_err(|e| network_error("Baidu geoconv request failed", e, ak))?;
    let status = response.status();
    let text = response
        .text()
        .map_err(|e| network_error("failed to read Baidu geoconv response", e, ak))?;
    if !status.is_success() {
        return Err(network_error(
            &format!("Baidu geoconv HTTP {}", status.as_u16()),
            text.trim(),
            ak,
        ));
    }
    let parsed: GeoconvResponse = serde_json::from_str(&text)
        .map_err(|e| network_error("invalid Baidu geoconv JSON", e, ak))?;
    if parsed.status != 0 {
        let detail = parsed
            .message
            .unwrap_or_else(|| format!("status {}", parsed.status));
        return Err(network_error("Baidu geoconv failed", detail, ak));
    }
    if parsed.result.len() != chunk.len() {
        return Err(CliError::Network(format!(
            "Baidu geoconv returned {} points for {} inputs",
            parsed.result.len(),
            chunk.len()
        )));
    }
    Ok(parsed.result.into_iter().map(|p| (p.x, p.y)).collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};
    use std::net::TcpListener;
    use std::thread;

    fn serve_once(body: &'static str) -> String {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buf = [0u8; 4096];
            let _ = stream.read(&mut buf);
            let response = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                body.len()
            );
            let _ = stream.write_all(response.as_bytes());
        });
        format!("http://{addr}/geoconv/v2/")
    }

    #[test]
    fn parses_mock_geoconv_and_keeps_order() {
        let url =
            serve_once(r#"{"status":0,"result":[{"x":116.41,"y":39.92},{"x":116.42,"y":39.93}]}"#);
        let config = Config {
            baidu_ak: Some("test-ak".to_owned()),
            baidu_geoconv_url: url,
            ..Config::default()
        };
        let out = geoconv(
            &config,
            &[(116.40, 39.91), (116.41, 39.92)],
            GeoconvModel::Wgs84ToBd09,
        )
        .unwrap();
        assert_eq!(out, vec![(116.41, 39.92), (116.42, 39.93)]);
    }

    #[test]
    fn missing_ak_is_invalid_input() {
        let config = Config::default();
        let err = geoconv(&config, &[(116.4, 39.9)], GeoconvModel::Gcj02ToBd09).unwrap_err();
        assert!(matches!(err, CliError::InvalidInput(_)));
    }

    #[test]
    fn failed_request_does_not_leak_ak() {
        let secret = "secret-ak-should-not-leak";
        let config = Config {
            baidu_ak: Some(secret.to_owned()),
            baidu_geoconv_url: "http://127.0.0.1:1/geoconv/v2/".to_owned(),
            ..Config::default()
        };
        let err = geoconv(&config, &[(116.4, 39.9)], GeoconvModel::Wgs84ToBd09).unwrap_err();
        let message = err.to_string();
        assert!(
            !message.contains(secret),
            "Baidu error leaked the AK: {message}"
        );
        assert!(
            !message.contains("ak=secret"),
            "Baidu error leaked the AK query: {message}"
        );
    }

    #[test]
    fn redact_ak_strips_query_and_raw_secret() {
        let secret = "secret-ak-should-not-leak";
        let raw = format!(
            "error sending request for url (http://127.0.0.1:1/geoconv/v2/?coords=1,2&model=2&ak={secret}&output=json)"
        );
        let redacted = redact_ak(&raw, secret);
        assert!(!redacted.contains(secret));
        assert!(redacted.contains("ak=***"));
    }
}
