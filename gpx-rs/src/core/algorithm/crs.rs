//! WGS84 ↔ GCJ-02 conversion and the default mainland conversion mask.
//!
//! GCJ-02 has no published official parameters. This module implements the widely used
//! community formula (Krasovsky 1940 ellipsoid plus the polynomial/sine offset). The inverse
//! is a fixed-point iteration of that forward transform. Results are consistent with the
//! formula; they are not a surveyed ground truth.
//!
//! BD-09 is out of scope here: Baidu's service owns that conversion.

/// Semi-major axis of the Krasovsky 1940 ellipsoid, in meters.
const KRASOVSKY_A: f64 = 6_378_245.0;
/// Square of the first eccentricity of the Krasovsky 1940 ellipsoid.
const KRASOVSKY_EE: f64 = 0.006_693_421_622_965_943;
/// Stop iterating when both axes move by less than this many degrees.
const INVERSE_TOLERANCE_DEG: f64 = 1e-9;
/// Upper bound on inverse iterations. The offset field is smooth enough to converge sooner.
const INVERSE_MAX_ITERATIONS: usize = 30;

/// Axis-aligned rectangle in degrees, `west,south,east,north`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CrsBBox {
    pub west: f64,
    pub south: f64,
    pub east: f64,
    pub north: f64,
}

impl CrsBBox {
    /// Inclusive containment.
    pub fn contains(self, lng: f64, lat: f64) -> bool {
        (self.west..=self.east).contains(&lng) && (self.south..=self.north).contains(&lat)
    }
}

/// Community rectangle used by the common GCJ-02 ports. Outside it the offset is the identity.
pub const DEFAULT_CHINA_MASK: CrsBBox = CrsBBox {
    west: 72.004,
    south: 0.8293,
    east: 137.8347,
    north: 55.8271,
};

/// Most of Hong Kong SAR, south of the Shenzhen River corridor. The north edge stays
/// below Huanggang / Lok Ma Chau so those mainland points convert. Lo Wu sits further
/// north and is covered by [`HONG_KONG_LOWU_EXCLUSION`]. Sha Tau Kok is left to
/// `--mask-bbox` / `--exclude-bbox`.
pub const HONG_KONG_EXCLUSION: CrsBBox = CrsBBox {
    west: 113.825,
    south: 22.143,
    east: 114.442,
    north: 22.515,
};

/// Lo Wu and the northern East Rail sample (highest latitude 22.52818 N). The north
/// edge stays south of Shenzhen Luohu (about 22.532 N) and of Luohu after the GCJ-02
/// southward shift (about 22.529 N), so a WGS84→GCJ-02→WGS84 round trip still converts
/// Luohu. The west edge stays east of Huanggang (about 114.075 E).
pub const HONG_KONG_LOWU_EXCLUSION: CrsBBox = CrsBBox {
    west: 114.100,
    south: 22.515,
    east: 114.130,
    north: 22.5286,
};

/// Macau, including the peninsula, Taipa and Coloane. North edge stays south of Gongbei
/// (about 22.216 N) and of Zhuhai 22.213 N after the GCJ-02 southward shift (about
/// 22.210 N), so a round trip does not skip that mainland point.
pub const MACAU_EXCLUSION: CrsBBox = CrsBBox {
    west: 113.528,
    south: 22.076,
    east: 113.610,
    north: 22.2095,
};

/// Taiwan main island and Penghu. Kinmen and Matsu sit on the Fujian coast and are left to
/// the manual `--exclude-bbox` / `--mask-bbox` flags.
pub const TAIWAN_EXCLUSION: CrsBBox = CrsBBox {
    west: 119.30,
    south: 21.85,
    east: 122.05,
    north: 25.35,
};

/// Default exclusions: Hong Kong, Macau and Taiwan stay WGS84 unless the caller forces a mask.
pub const DEFAULT_HMT_EXCLUSIONS: [CrsBBox; 4] = [
    HONG_KONG_EXCLUSION,
    HONG_KONG_LOWU_EXCLUSION,
    MACAU_EXCLUSION,
    TAIWAN_EXCLUSION,
];

/// Which points a conversion is allowed to move.
#[derive(Debug, Clone, PartialEq)]
pub struct ConversionMask {
    /// Rectangle that replaces [`DEFAULT_CHINA_MASK`] when set.
    pub include: CrsBBox,
    /// Extra rectangles that stay unchanged.
    pub exclude: Vec<CrsBBox>,
    /// When true, every finite point is converted, including Hong Kong, Macau and Taiwan.
    pub force: bool,
}

impl Default for ConversionMask {
    fn default() -> Self {
        Self::mainland_default()
    }
}

impl ConversionMask {
    /// Mainland China rectangle, excluding Hong Kong, Macau and Taiwan.
    pub fn mainland_default() -> Self {
        Self {
            include: DEFAULT_CHINA_MASK,
            exclude: DEFAULT_HMT_EXCLUSIONS.to_vec(),
            force: false,
        }
    }

    /// Convert every point.
    pub fn force_all() -> Self {
        Self {
            include: DEFAULT_CHINA_MASK,
            exclude: Vec::new(),
            force: true,
        }
    }

    /// Whether a conversion may change this point.
    pub fn should_convert(&self, lng: f64, lat: f64) -> bool {
        if !lng.is_finite() || !lat.is_finite() {
            return false;
        }
        if self.force {
            return true;
        }
        if !self.include.contains(lng, lat) {
            return false;
        }
        !self.exclude.iter().any(|bbox| bbox.contains(lng, lat))
    }
}

/// Whether `(lng, lat)` lies outside the community China rectangle.
pub fn out_of_china(lng: f64, lat: f64) -> bool {
    !DEFAULT_CHINA_MASK.contains(lng, lat)
}

/// WGS84 → GCJ-02. Points outside the community China rectangle are returned unchanged.
pub fn wgs84_to_gcj02(lng: f64, lat: f64) -> (f64, f64) {
    if out_of_china(lng, lat) {
        return (lng, lat);
    }
    let (dlng, dlat) = offset_degrees(lng, lat);
    (lng + dlng, lat + dlat)
}

/// GCJ-02 → WGS84 by iterating the forward transform. Points outside the community China
/// rectangle are returned unchanged.
pub fn gcj02_to_wgs84(lng: f64, lat: f64) -> (f64, f64) {
    if out_of_china(lng, lat) {
        return (lng, lat);
    }
    let mut wgs_lng = lng;
    let mut wgs_lat = lat;
    for _ in 0..INVERSE_MAX_ITERATIONS {
        let (gcj_lng, gcj_lat) = wgs84_to_gcj02(wgs_lng, wgs_lat);
        let dlng = gcj_lng - lng;
        let dlat = gcj_lat - lat;
        wgs_lng -= dlng;
        wgs_lat -= dlat;
        if dlng.abs() < INVERSE_TOLERANCE_DEG && dlat.abs() < INVERSE_TOLERANCE_DEG {
            break;
        }
    }
    (wgs_lng, wgs_lat)
}

/// Offset in degrees of the community GCJ-02 formula at a WGS84 point. Caller must already
/// know the point is inside China.
fn offset_degrees(lng: f64, lat: f64) -> (f64, f64) {
    let mut dlat = transform_lat(lng - 105.0, lat - 35.0);
    let mut dlng = transform_lng(lng - 105.0, lat - 35.0);
    let rad_lat = lat / 180.0 * std::f64::consts::PI;
    let mut magic = rad_lat.sin();
    magic = 1.0 - KRASOVSKY_EE * magic * magic;
    let sqrt_magic = magic.sqrt();
    dlat = (dlat * 180.0)
        / ((KRASOVSKY_A * (1.0 - KRASOVSKY_EE)) / (magic * sqrt_magic) * std::f64::consts::PI);
    dlng = (dlng * 180.0) / (KRASOVSKY_A / sqrt_magic * rad_lat.cos() * std::f64::consts::PI);
    (dlng, dlat)
}

fn transform_lat(x: f64, y: f64) -> f64 {
    let mut ret = -100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * x.abs().sqrt();
    ret += (20.0 * (6.0 * x * std::f64::consts::PI).sin()
        + 20.0 * (2.0 * x * std::f64::consts::PI).sin())
        * 2.0
        / 3.0;
    ret += (20.0 * (y * std::f64::consts::PI).sin()
        + 40.0 * (y / 3.0 * std::f64::consts::PI).sin())
        * 2.0
        / 3.0;
    ret += (160.0 * (y / 12.0 * std::f64::consts::PI).sin()
        + 320.0 * (y * std::f64::consts::PI / 30.0).sin())
        * 2.0
        / 3.0;
    ret
}

fn transform_lng(x: f64, y: f64) -> f64 {
    let mut ret = 300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * x.abs().sqrt();
    ret += (20.0 * (6.0 * x * std::f64::consts::PI).sin()
        + 20.0 * (2.0 * x * std::f64::consts::PI).sin())
        * 2.0
        / 3.0;
    ret += (20.0 * (x * std::f64::consts::PI).sin()
        + 40.0 * (x / 3.0 * std::f64::consts::PI).sin())
        * 2.0
        / 3.0;
    ret += (150.0 * (x / 12.0 * std::f64::consts::PI).sin()
        + 300.0 * (x / 30.0 * std::f64::consts::PI).sin())
        * 2.0
        / 3.0;
    ret
}

#[cfg(test)]
mod tests {
    use super::*;

    fn haversine_m(lng1: f64, lat1: f64, lng2: f64, lat2: f64) -> f64 {
        let r = 6_371_000.0;
        let p1 = lat1.to_radians();
        let p2 = lat2.to_radians();
        let dp = (lat2 - lat1).to_radians();
        let dl = (lng2 - lng1).to_radians();
        let a = (dp / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
        2.0 * r * a.sqrt().asin()
    }

    #[test]
    fn beijing_wgs84_moves_by_hundreds_of_meters() {
        let (lng, lat) = (116.397428, 39.90923);
        let (gcj_lng, gcj_lat) = wgs84_to_gcj02(lng, lat);
        let dist = haversine_m(lng, lat, gcj_lng, gcj_lat);
        assert!(
            (100.0..800.0).contains(&dist),
            "Beijing offset {dist} m is outside the expected GCJ-02 range"
        );
        assert_ne!((gcj_lng, gcj_lat), (lng, lat));
    }

    #[test]
    fn tokyo_and_paris_are_identity() {
        assert_eq!(wgs84_to_gcj02(139.767, 35.681), (139.767, 35.681));
        assert_eq!(gcj02_to_wgs84(2.3522, 48.8566), (2.3522, 48.8566));
        assert!(out_of_china(139.767, 35.681));
    }

    #[test]
    fn iterative_inverse_round_trips_beijing() {
        let (lng, lat) = (116.397428, 39.90923);
        let (gcj_lng, gcj_lat) = wgs84_to_gcj02(lng, lat);
        let (back_lng, back_lat) = gcj02_to_wgs84(gcj_lng, gcj_lat);
        let err = haversine_m(lng, lat, back_lng, back_lat);
        assert!(err < 0.01, "round-trip error {err} m");
        let (again_lng, again_lat) = wgs84_to_gcj02(back_lng, back_lat);
        let fwd = haversine_m(gcj_lng, gcj_lat, again_lng, again_lat);
        assert!(fwd < 0.01, "forward consistency {fwd} m");
    }

    #[test]
    fn default_mask_skips_hong_kong_macau_taiwan_and_keeps_beijing() {
        let mask = ConversionMask::mainland_default();
        // Lo Wu, East Rail sample.
        assert!(!mask.should_convert(114.1135146, 22.5281800));
        // Macau peninsula.
        assert!(!mask.should_convert(113.5439, 22.1987));
        // Taipei.
        assert!(!mask.should_convert(121.5654, 25.0330));
        // Beijing.
        assert!(mask.should_convert(116.397428, 39.90923));
        // Shenzhen Futian is mainland and must convert by default.
        assert!(mask.should_convert(114.0514, 22.5408));
        // Shenzhen Luohu and Huanggang sit north of the main Hong Kong box.
        assert!(mask.should_convert(114.1178, 22.5317));
        assert!(mask.should_convert(114.0750, 22.5200));
        // Zhuhai Gongbei is mainland and must convert by default.
        assert!(mask.should_convert(113.549, 22.216));
        assert!(mask.should_convert(113.5490, 22.2130));
        // Tokyo is outside the China rectangle.
        assert!(!mask.should_convert(139.767, 35.681));
        // After WGS84→GCJ-02 the same mainland points must still convert back.
        for (lng, lat) in [
            (114.1178, 22.5317),
            (114.0750, 22.5200),
            (114.1178, 22.5360),
            (114.1178, 22.5370),
            (113.5490, 22.2130),
        ] {
            let (gcj_lng, gcj_lat) = wgs84_to_gcj02(lng, lat);
            assert!(
                mask.should_convert(gcj_lng, gcj_lat),
                "GCJ-02 ({gcj_lng}, {gcj_lat}) from WGS84 ({lng}, {lat}) must convert back"
            );
        }
    }

    #[test]
    fn force_mask_converts_hong_kong() {
        let mask = ConversionMask::force_all();
        assert!(mask.should_convert(114.1135146, 22.5281800));
        assert!(mask.should_convert(139.767, 35.681));
    }

    #[test]
    fn custom_include_and_exclude_rectangles() {
        let mut mask = ConversionMask::mainland_default();
        mask.include = CrsBBox {
            west: 113.75,
            south: 22.45,
            east: 114.65,
            north: 22.90,
        };
        mask.exclude.push(CrsBBox {
            west: 114.00,
            south: 22.45,
            east: 114.45,
            north: 22.56,
        });
        // Shenzhen north of both the Hong Kong exclusion and the extra exclusion.
        assert!(mask.should_convert(114.06, 22.60));
        // Inside the extra exclusion.
        assert!(!mask.should_convert(114.11, 22.53));
        // Beijing is outside the replacement include rectangle.
        assert!(!mask.should_convert(116.40, 39.90));
    }
}
