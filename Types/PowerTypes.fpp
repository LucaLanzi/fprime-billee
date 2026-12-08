module Billee {

    @ Identifies which physical INA780B sensor a PowerReading came from
    enum InaSensorId: U8 {
        DRIVE1 = 1 @< Drivetrain motor 1 INA780B (I2C0, 0x40)
        DRIVE2 = 2 @< Drivetrain motor 2 INA780B (I2C0, 0x41)
        DRIVE3 = 3 @< Drivetrain motor 3 INA780B (I2C0, 0x43)
        DRIVE4 = 4 @< Drivetrain motor 4 INA780B (I2C0, 0x44)
        DRIVE5 = 5 @< Drivetrain motor 5 INA780B (I2C0, 0x45)
        DRIVE6 = 6 @< Drivetrain motor 6 INA780B (I2C0, 0x47)
        ARM = 7 @< Arm subsystem INA780B (I2C0, 0x4C)
        SCIENCE = 8 @< Science subsystem INA780B (I2C0, 0x4D)
        LOGIC = 9 @< Logic board INA780B (I2C0, 0x4F)
    }

    struct PowerReading {
        voltage: F32 @< Voltage reading in volts
        current: F32 @< Current reading in amps
        power: F32 @< Power reading in watts
        sourceId: InaSensorId @< Which physical sensor this reading came from
        timestamp: U32 @< Timestamp of reading
        valid: bool @< true = this cycle's I2C read succeeded; false = values are stale/last-known and must not be used for fault protection
    }

    @ One sensor's reading as recorded by DataProducer into a data product. The time is taken
    @ once per InaManager poll, so all 9 sensors of one poll share the same seconds/useconds.
    struct PowerSample {
        seconds: U32 @< Time of the poll (ZephyrTime: uptime unless the clock was set), seconds
        useconds: U32 @< Time of the poll, microseconds part
        sensor: InaSensorId @< Which physical sensor
        voltage: F32 @< Volts
        current: F32 @< Amps
        power: F32 @< Watts
        valid: bool @< false = the I2C read failed and the values are stale
    }

    @ Voltage/current fault thresholds for one subsystem. Used both as the FPManager
    @ per-subsystem parameter type and as the matching telemetry point.
    struct PowerBounds {
        vbusFaultLow: F32 @< Undervoltage fault threshold in volts (only checked while commanded ON and settled)
        vbusFaultHigh: F32 @< Overvoltage fault threshold in volts
        currentFaultHigh: F32 @< Overcurrent fault threshold in amps, per sensor (applied as +/-)
    }

    @ Per-wheel fault-protection exemptions for FPManager, one field per wheel (DRIVE1..DRIVE6,
    @ matching InaSensorId). true = FPManager ignores that wheel's INA780B entirely (no OC/OV/UV evaluation).
    struct DriveSensorExemptions {
        DRIVE1: bool @< Exempt drivetrain wheel 1
        DRIVE2: bool @< Exempt drivetrain wheel 2
        DRIVE3: bool @< Exempt drivetrain wheel 3
        DRIVE4: bool @< Exempt drivetrain wheel 4
        DRIVE5: bool @< Exempt drivetrain wheel 5
        DRIVE6: bool @< Exempt drivetrain wheel 6
    } default {DRIVE1 = false, DRIVE2 = false, DRIVE3 = false, DRIVE4 = false, DRIVE5 = false, DRIVE6 = false}

    @ Broadcasts a single sensor's power reading, tagged with the subsystem it belongs to.
    @ Used by InaManager to forward readings to FPManager.
    port PowerReadingPort(
        subsystem: Billee.Subsystems @< Subsystem this reading belongs to
        reading: Billee.PowerReading @< The reading itself
    )

}
