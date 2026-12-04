//! Sensor device IDs, the sensor bits of SYS_STATUS and the memory of the processor, for the setup summary.

use std::time::Instant;

use mavlink::dialects::ardupilotmega::MavMessage;

use crate::ftp;
use crate::vehicle::Target;

/// What a sensor device ID tells: the chip and where it is connected.
#[derive(Debug, PartialEq)]
pub struct Device {
    /// `None` when the device type is not in the tables of the app.
    pub chip: Option<&'static str>,
    pub bus: String,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    Imu,
    Compass,
    Baro,
}

/// Decodes a device ID of ArduPilot (`AP_HAL::Device`) or PX4 (`device::Device`). Both use the same layout: bus
/// type in bits 0–2, bus in bits 3–7, address in bits 8–15 and device type in bits 16–23. `None` for no device.
pub fn decode(id: u32, kind: Kind, px4: bool) -> Option<Device> {
    if id == 0 {
        return None;
    }
    let bus_type = id & 0x7;
    let bus = (id >> 3) & 0x1f;
    let address = (id >> 8) & 0xff;
    let devtype = ((id >> 16) & 0xff) as u8;
    let table = match (px4, kind) {
        (true, _) => PX4_SENSORS,
        (false, Kind::Imu) => AP_IMU,
        (false, Kind::Compass) => AP_COMPASS,
        (false, Kind::Baro) => AP_BARO,
    };
    let chip = table.iter().find(|(t, _)| *t == devtype).map(|(_, n)| *n);
    let bus = match (bus_type, px4) {
        (1, _) => format!("I2C bus {bus}, address 0x{address:02X}"),
        (2, _) => format!("SPI bus {bus}"),
        (3, _) => format!("DroneCAN bus {bus}, node {address}"),
        (4, _) => "Simulation".into(),
        (5, false) => "MSP".into(),
        (5, true) | (6, false) => format!("Serial {bus}"),
        (6, true) => "MAVLink".into(),
        _ => format!("Bus type {bus_type}"),
    };
    Some(Device { chip, bus })
}

/// Whether a device is on the flight controller board, from its bus. `None` when the bus does not tell.
/// SPI is on the board. DroneCAN, MSP and serial devices are external. ArduPilot treats I2C bus 0 as the internal
/// bus and all other I2C buses as external, unless the board sets HAL_I2C_INTERNAL_MASK. PX4 boards set their
/// external I2C buses one by one.
pub fn on_board(id: u32, px4: bool) -> Option<bool> {
    if id == 0 {
        return None;
    }
    match (id & 0x7, px4) {
        (2, _) => Some(true),
        (3, _) | (5, _) | (6, _) => Some(false),
        (1, false) => Some((id >> 3) & 0x1f == 0),
        _ => None,
    }
}

/// The parameters that hold the device IDs: (kind, role, parameter).
pub fn id_params(px4: bool) -> Vec<(Kind, String, String)> {
    let mut out = Vec::new();
    for i in 0..3 {
        let n = i + 1;
        let (imu, mag, baro) = if px4 {
            (
                format!("CAL_ACC{i}_ID"),
                format!("CAL_MAG{i}_ID"),
                format!("CAL_BARO{i}_ID"),
            )
        } else {
            let suffix = if n == 1 { String::new() } else { n.to_string() };
            (
                format!("INS_ACC{suffix}_ID"),
                format!("COMPASS_DEV_ID{suffix}"),
                format!("BARO{n}_DEVID"),
            )
        };
        out.push((Kind::Imu, format!("IMU {n}"), imu));
        out.push((Kind::Compass, format!("Compass {n}"), mag));
        out.push((Kind::Baro, format!("Barometer {n}"), baro));
    }
    out.sort_by_key(|(kind, role, _)| (*kind as u8, role.clone()));
    out
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Health {
    Ok,
    Unhealthy,
    Disabled,
    /// Logging that waits for the vehicle to arm.
    Idle,
}

/// The present sensors of SYS_STATUS and their state.
pub fn health(present: u32, enabled: u32, healthy: u32) -> Vec<(&'static str, Health)> {
    SENSOR_BITS
        .iter()
        .filter(|(bit, _)| present & bit != 0)
        .map(|&(bit, name)| {
            let state = if bit == LOGGING {
                // ArduPilot enables the logging bit only while it writes a log, normally while armed. A failure
                // shows also while the vehicle does not log.
                match (healthy & bit != 0, enabled & bit != 0) {
                    (false, _) => Health::Unhealthy,
                    (true, false) => Health::Idle,
                    (true, true) => Health::Ok,
                }
            } else if enabled & bit == 0 {
                Health::Disabled
            } else if healthy & bit == 0 {
                Health::Unhealthy
            } else {
                Health::Ok
            };
            (name, state)
        })
        .collect()
}

const LOGGING: u32 = 1 << 24;

/// MAV_SYS_STATUS_SENSOR.
const SENSOR_BITS: &[(u32, &str)] = &[
    (1 << 0, "Gyro"),
    (1 << 1, "Accelerometer"),
    (1 << 2, "Compass"),
    (1 << 3, "Barometer"),
    (1 << 4, "Airspeed"),
    (1 << 5, "GPS"),
    (1 << 6, "Optical flow"),
    (1 << 7, "Vision position"),
    (1 << 8, "Laser position"),
    (1 << 9, "External ground truth"),
    (1 << 10, "Rate control"),
    (1 << 11, "Attitude control"),
    (1 << 12, "Yaw position"),
    (1 << 13, "Altitude control"),
    (1 << 14, "Position control"),
    (1 << 15, "Motor outputs"),
    (1 << 16, "RC receiver"),
    (1 << 17, "Gyro 2"),
    (1 << 18, "Accelerometer 2"),
    (1 << 19, "Compass 2"),
    (1 << 20, "Geofence"),
    (1 << 21, "AHRS"),
    (1 << 22, "Terrain"),
    (1 << 23, "Reverse motor"),
    (LOGGING, "Logging"),
    (1 << 25, "Battery"),
    (1 << 26, "Proximity"),
    (1 << 27, "Satellite link"),
    (1 << 28, "Pre-arm checks"),
    (1 << 29, "Obstacle avoidance"),
    (1 << 30, "Propulsion"),
];

/// One RAM region of `@SYS/memory.txt`.
#[derive(Clone, Debug, PartialEq)]
pub struct Region {
    pub start: u32,
    pub size: u32,
    pub free: u32,
}

/// The RAM of an ArduPilot flight controller (ChibiOS), from the virtual file `@SYS/memory.txt`.
#[derive(Clone, Debug, PartialEq)]
pub struct Memory {
    pub regions: Vec<Region>,
}

impl Memory {
    /// Parses lines as "START=0x24000000 LEN=512k FREE=524280 LRG=524280 TYPE=4".
    pub fn parse(text: &str) -> Option<Self> {
        let field = |line: &str, key: &str| -> Option<String> {
            let at = line.find(key)? + key.len();
            Some(line[at..].split_whitespace().next()?.to_string())
        };
        let regions: Vec<Region> = text
            .lines()
            .filter_map(|line| {
                let start = u32::from_str_radix(field(line, "START=")?.trim_start_matches("0x"), 16).ok()?;
                let size = field(line, "LEN=")?.trim_end_matches('k').parse::<u32>().ok()? * 1024;
                let free = field(line, "FREE=")?.parse().ok()?;
                Some(Region { start, size, free })
            })
            .collect();
        (!regions.is_empty()).then_some(Self { regions })
    }

    pub fn total(&self) -> u32 {
        self.regions.iter().map(|r| r.size).sum()
    }

    pub fn free(&self) -> u32 {
        self.regions.iter().map(|r| r.free).sum()
    }

    /// The STM32 family that has this memory map. ArduPilot does not send the processor type.
    pub fn family(&self) -> Option<&'static str> {
        let has = |start: u32| self.regions.iter().any(|r| r.start == start);
        if has(0x2400_0000) {
            Some("STM32H7")
        } else if has(0x2002_0000) {
            Some("STM32F7")
        } else if has(0x1000_0000) {
            // Core-coupled memory: the F4 and the G4 have it at this address.
            Some("STM32F4 or STM32G4")
        } else {
            None
        }
    }
}

const MEMORY_FILE: &str = "@SYS/memory.txt";

/// Reads `@SYS/memory.txt` once, when the summary asks for it.
#[derive(Default)]
pub enum MemoryRead {
    #[default]
    Idle,
    Reading(ftp::Read),
    Done(Result<Memory, String>),
}

impl MemoryRead {
    pub fn start(&mut self, target: Target, now: Instant) -> Option<MavMessage> {
        if !matches!(self, Self::Idle) {
            return None;
        }
        let (read, first) = ftp::Read::start(MEMORY_FILE, target, now);
        *self = Self::Reading(read);
        Some(first)
    }

    pub fn handle(&mut self, msg: &MavMessage, now: Instant) -> Vec<MavMessage> {
        match self {
            Self::Reading(read) => {
                let step = read.handle(msg, now);
                self.finish(step)
            }
            _ => Vec::new(),
        }
    }

    pub fn tick(&mut self, now: Instant) -> Vec<MavMessage> {
        match self {
            Self::Reading(read) => {
                let step = read.tick(now);
                self.finish(step)
            }
            _ => Vec::new(),
        }
    }

    fn finish(&mut self, (out, result): ftp::Step) -> Vec<MavMessage> {
        if let Some(result) = result {
            *self = Self::Done(result.and_then(|bytes| {
                Memory::parse(&String::from_utf8_lossy(&bytes)).ok_or_else(|| "The memory file is empty".to_string())
            }));
        }
        out
    }
}

/// ArduPilot `AP_InertialSensor_Backend.h`.
const AP_IMU: &[(u8, &str)] = &[
    (0x09, "BMI160"),
    (0x10, "L3G4200D"),
    (0x11, "LSM303D"),
    (0x12, "BMA180"),
    (0x13, "MPU6000"),
    (0x16, "MPU9250"),
    (0x17, "IIS328DQ"),
    (0x18, "LSM9DS1"),
    (0x21, "MPU6000"),
    (0x22, "L3GD20"),
    (0x24, "MPU9250"),
    (0x25, "I3G4250D"),
    (0x26, "LSM9DS1"),
    (0x27, "ICM20789"),
    (0x28, "ICM20689"),
    (0x29, "BMI055"),
    (0x2A, "SITL"),
    (0x2B, "BMI088"),
    (0x2C, "ICM20948"),
    (0x2D, "ICM20648"),
    (0x2E, "ICM20649"),
    (0x2F, "ICM20602"),
    (0x30, "ICM20601"),
    (0x31, "ADIS1647X"),
    (0x32, "SERIAL"),
    (0x33, "ICM40609"),
    (0x34, "ICM42688"),
    (0x35, "ICM42605"),
    (0x36, "ICM40605"),
    (0x37, "IIM42652"),
    (0x38, "BMI270"),
    (0x39, "BMI085"),
    (0x3A, "ICM42670"),
    (0x3B, "ICM45686"),
    (0x3C, "SCHA63T"),
    (0x3D, "IIM42653"),
    (0x3E, "LSM6DSV16X"),
    (0x3F, "ASM330"),
    (0x40, "ADIS16607"),
    (0x41, "ZEROONE_FPGA_SCH16T"),
    (0x42, "LSM6DSV32X"),
    (0x43, "LSM6DSK320X"),
    (0x44, "ICM56686"),
];

/// ArduPilot `AP_Compass_Backend.h`.
const AP_COMPASS: &[(u8, &str)] = &[
    (0x01, "HMC5883_OLD"),
    (0x02, "LSM303D"),
    (0x04, "AK8963"),
    (0x05, "BMM150"),
    (0x06, "LSM9DS1"),
    (0x07, "HMC5883"),
    (0x08, "LIS3MDL"),
    (0x09, "AK09916"),
    (0x0A, "IST8310"),
    (0x0B, "ICM20948"),
    (0x0C, "MMC3416"),
    (0x0D, "QMC5883L"),
    (0x0E, "MAG3110"),
    (0x0F, "SITL"),
    (0x10, "IST8308"),
    (0x11, "RM3100"),
    (0x12, "RM3100_2"),
    (0x13, "MMC5983"),
    (0x14, "AK09918"),
    (0x15, "AK09915"),
    (0x16, "QMC5883P"),
    (0x17, "BMM350"),
    (0x18, "IIS2MDC"),
    (0x1A, "AF9838"),
    (0x1B, "AK09940A"),
];

/// ArduPilot `AP_Baro_Backend.h`.
const AP_BARO: &[(u8, &str)] = &[
    (0x01, "SITL"),
    (0x02, "BMP085"),
    (0x03, "BMP280"),
    (0x04, "BMP388"),
    (0x05, "DPS280"),
    (0x06, "DPS310"),
    (0x07, "FBM320"),
    (0x08, "ICM20789"),
    (0x09, "KELLERLD"),
    (0x0A, "LPS2XH"),
    (0x0B, "MS5611"),
    (0x0C, "SPL06"),
    (0x0D, "UAVCAN"),
    (0x0E, "MSP"),
    (0x0F, "ICP101XX"),
    (0x10, "ICP201XX"),
    (0x11, "MS5607"),
    (0x12, "MS5837_30BA"),
    (0x13, "MS5637"),
    (0x14, "BMP390"),
    (0x15, "BMP581"),
    (0x16, "SPA06"),
    (0x17, "AUAV"),
    (0x18, "MS5837_02BA"),
];

/// PX4 `src/drivers/drv_sensor.h`. One list for all sensor types.
const PX4_SENSORS: &[(u8, &str)] = &[
    (0x01, "HMC5883"),
    (0x03, "MAGSIM"),
    (0x04, "AK8963"),
    (0x05, "LIS3MDL"),
    (0x06, "IST8310"),
    (0x07, "RM3100"),
    (0x08, "QMC5883L"),
    (0x09, "AK09916"),
    (0x0A, "VCM1193L"),
    (0x0B, "IST8308"),
    (0x0D, "MMC5983MA"),
    (0x0E, "IIS2MDC"),
    (0x0F, "QMC5883P"),
    (0x10, "AF9838"),
    (0x11, "LSM303D"),
    (0x12, "LSM6DSV"),
    (0x13, "LSM6DSV32X"),
    (0x14, "SIM"),
    (0x15, "SIM"),
    (0x16, "SIM"),
    (0x17, "LSM6DSK320X"),
    (0x18, "LSM6DSV80X"),
    (0x19, "LSM6DSV320X"),
    (0x21, "MPU6000"),
    (0x22, "L3GD20"),
    (0x24, "MPU9250"),
    (0x25, "ICM20649"),
    (0x26, "ICM42688P"),
    (0x27, "ICM40609D"),
    (0x28, "ICM20948"),
    (0x29, "ICM42605"),
    (0x2A, "ICM42670P"),
    (0x2B, "IIM42652"),
    (0x2C, "IAM20680HP"),
    (0x2D, "ICM42686P"),
    (0x2E, "IIM42653"),
    (0x2F, "IIM20670"),
    (0x31, "MB12XX"),
    (0x32, "LL40LS"),
    (0x33, "MPU6050"),
    (0x34, "ICM45686"),
    (0x35, "MPU6050"),
    (0x36, "MPU6500"),
    (0x37, "BMI270"),
    (0x38, "ICM20602"),
    (0x39, "ICM56686"),
    (0x3A, "ICM20608G"),
    (0x3C, "ICM20689"),
    (0x3D, "MS5611"),
    (0x3E, "MS5607"),
    (0x3F, "BMP280"),
    (0x40, "LPS25H"),
    (0x41, "BMI055"),
    (0x42, "BMI055"),
    (0x43, "BMM150"),
    (0x44, "LSM9DS1_AG"),
    (0x45, "LSM9DS1_M"),
    (0x46, "ETS3"),
    (0x47, "MS4515"),
    (0x48, "MS4525DO"),
    (0x49, "MS5525DSO"),
    (0x4A, "SDP31"),
    (0x4B, "SDP32"),
    (0x4C, "SDP33"),
    (0x4D, "TCBP001TA"),
    (0x4E, "MS5837"),
    (0x4F, "SPL06"),
    (0x50, "LPS33HW"),
    (0x51, "MPL3115A2"),
    (0x52, "FXOS8701C"),
    (0x53, "DLVR"),
    (0x54, "FXAS2100C"),
    (0x55, "ANALOG"),
    (0x56, "ZEROONE_SCH16T"),
    (0x57, "ADIS16448"),
    (0x58, "ADIS16470"),
    (0x59, "ADIS16477"),
    (0x5A, "ADIS16507"),
    (0x5B, "SCH16T"),
    (0x5C, "ADIS16607"),
    (0x5D, "ADIS1650X"),
    (0x5E, "ADIS1657X"),
    (0x5F, "MPC2520"),
    (0x60, "LPS22HB"),
    (0x61, "LSM303AGR"),
    (0x62, "LSM303AGR"),
    (0x63, "ADIS16497"),
    (0x65, "BAROSIM"),
    (0x66, "BMI088"),
    (0x67, "BMP388"),
    (0x68, "DPS310"),
    (0x69, "PCA9685"),
    (0x6A, "BMI088"),
    (0x6B, "ATXXXX"),
    (0x6C, "BMI085"),
    (0x6D, "BMI085"),
    (0x6E, "BMP390"),
    (0x6F, "BMP581"),
    (0x70, "LL40LS"),
    (0x71, "MAPPYDOT"),
    (0x72, "MB12XX"),
    (0x73, "LIGHTWARE_LASER"),
    (0x74, "SRF02"),
    (0x75, "TERARANGER"),
    (0x76, "VL53L0X"),
    (0x77, "DPS368"),
    (0x7A, "RGBLED"),
    (0x7B, "RGBLED_NCP5623C"),
    (0x7C, "SMBUS"),
    (0x7D, "IRLOCK"),
    (0x7E, "PCF8583"),
    (0x7F, "BST"),
    (0x80, "UAVCAN"),
    (0x81, "UAVCAN"),
    (0x82, "UAVCAN"),
    (0x83, "UAVCAN"),
    (0x84, "UAVCAN"),
    (0x85, "UAVCAN"),
    (0x86, "UAVCAN"),
    (0x87, "UAVCAN"),
    (0x88, "UAVCAN"),
    (0x89, "UAVCAN"),
    (0x8A, "UAVCAN"),
    (0x90, "ADS1115"),
    (0x91, "VL53L1X"),
    (0x92, "CM8JL65"),
    (0x93, "LEDDARONE"),
    (0x94, "MAVLINK"),
    (0x95, "PGA460"),
    (0x96, "PX4FLOW"),
    (0x97, "TFMINI"),
    (0x98, "ULANDING"),
    (0x99, "AFBRS50"),
    (0x9A, "SIM"),
    (0x9B, "SRF05"),
    (0x9C, "GY_US42"),
    (0x9D, "BATMON_SMBUS"),
    (0x9E, "MCP23017"),
    (0x9F, "MCP23009"),
    (0xA0, "ASHTECH"),
    (0xA1, "EMLID_REACH"),
    (0xA2, "FEMTOMES"),
    (0xA3, "MTK"),
    (0xA4, "SBF"),
    (0xA5, "UBX"),
    (0xA6, "UBX_6"),
    (0xA7, "UBX_7"),
    (0xA8, "UBX_8"),
    (0xA9, "UBX_9"),
    (0xAA, "UBX_F9P"),
    (0xAB, "NMEA"),
    (0xAC, "UBX_10"),
    (0xAD, "UBX_20"),
    (0xAF, "SIM"),
    (0xB0, "MXS"),
    (0xB1, "SHT3X"),
    (0xB2, "MAVLINK"),
    (0xB3, "PMW3901"),
    (0xB4, "PAW3902"),
    (0xB5, "PX4FLOW"),
    (0xB6, "PAA3905"),
    (0xB7, "ICP101XX"),
    (0xB8, "ICP201XX"),
    (0xBF, "RGBLED_IS31FL3195"),
    (0xC0, "RGBLED_LP5562"),
    (0xD0, "INA226"),
    (0xD1, "INA228"),
    (0xD2, "VOXLPM"),
    (0xD3, "INA220"),
    (0xD4, "INA238"),
    (0xE0, "TF02PRO"),
    (0xE1, "VN100"),
    (0xE2, "VN200"),
    (0xE3, "VN300"),
    (0xE4, "ASP5033"),
    (0xE5, "BMM350"),
    (0xE6, "AUAV"),
    (0xE7, "AUAV"),
    (0xE8, "SPA06"),
    (0xE9, "RGBLED_AW2023"),
    (0xEA, "MICROSTRAIN"),
    (0xEB, "BAHRS"),
    (0xEC, "SBG"),
    (0xED, "ADS7953"),
    (0xEE, "MCP9808"),
    (0xEF, "TLA2528"),
    (0xF0, "TMP102"),
    (0xF1, "ADS7128"),
    (0xF2, "AK09940A"),
    (0xF3, "RGBLED_APA102"),
    (0xF4, "PTGL100"),
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn logging_is_idle_while_disarmed() {
        let state = |enabled, healthy| health(LOGGING, enabled, healthy)[0].1;
        assert_eq!(state(0, LOGGING), Health::Idle);
        assert_eq!(state(LOGGING, LOGGING), Health::Ok);
        assert_eq!(state(0, 0), Health::Unhealthy);
        // Other sensors keep the enabled flag first.
        assert_eq!(health(1, 0, 0)[0].1, Health::Disabled);
    }

    #[test]
    fn the_bus_tells_internal_from_external() {
        // MicoAir743v2: the built-in QMC5883L on I2C bus 0, a GPS compass on I2C bus 1.
        assert_eq!(on_board(855297, false), Some(true));
        assert_eq!(on_board(855305, false), Some(false));
        // ICM42688 on SPI.
        assert_eq!(on_board(0x34_00_0A, false), Some(true));
        assert_eq!(on_board(0x01_7D_03, false), Some(false));
        assert_eq!(on_board(855305, true), None);
        assert_eq!(on_board(0, false), None);
    }

    #[test]
    fn device_ids_of_a_dakefpv_h743() {
        // Measured on the vehicle: INS_ACC_ID, COMPASS_DEV_ID, BARO1_DEVID.
        let imu = decode(3_408_138, Kind::Imu, false).unwrap();
        assert_eq!((imu.chip, imu.bus.as_str()), (Some("ICM42688"), "SPI bus 1"));
        let mag = decode(855_297, Kind::Compass, false).unwrap();
        assert_eq!(mag.chip, Some("QMC5883L"));
        assert_eq!(mag.bus, "I2C bus 0, address 0x0D");
        let baro = decode(816_641, Kind::Baro, false).unwrap();
        assert_eq!(
            (baro.chip, baro.bus.as_str()),
            (Some("SPL06"), "I2C bus 0, address 0x76")
        );
        assert_eq!(decode(0, Kind::Imu, false), None);
        assert_eq!(decode(0x00FF_0001, Kind::Baro, false).unwrap().chip, None);
    }

    #[test]
    fn memory_of_a_dakefpv_h743() {
        // Read from the vehicle.
        let text = "MemInfoV1
START=0x30000000 LEN=256k FREE=   280 LRG=   280 TYPE=8
START=0x20000000 LEN=128k FREE= 96120 LRG= 96120 TYPE=2
START=0x24000000 LEN=512k FREE=524280 LRG=524280 TYPE=4
START=0x00000400 LEN= 63k FREE= 64504 LRG= 64504 TYPE=2
START=0x30040000 LEN= 32k FREE= 32760 LRG= 32760 TYPE=8
START=0x38000000 LEN= 64k FREE= 53096 LRG= 52248 TYPE=1
";
        let m = Memory::parse(text).unwrap();
        assert_eq!(m.regions.len(), 6);
        assert_eq!(m.total(), 1055 * 1024);
        assert_eq!(m.free(), 280 + 96_120 + 524_280 + 64_504 + 32_760 + 53_096);
        assert_eq!(m.family(), Some("STM32H7"));
        assert_eq!(Memory::parse("MemInfoV1\n"), None);
    }

    #[test]
    fn sys_status_bits_become_states() {
        let h = health(0b111, 0b011, 0b001);
        assert_eq!(
            h,
            [
                ("Gyro", Health::Ok),
                ("Accelerometer", Health::Unhealthy),
                ("Compass", Health::Disabled)
            ]
        );
    }
}
