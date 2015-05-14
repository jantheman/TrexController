using System;
using System.Threading;
using Microsoft.SPOT;
using Microsoft.SPOT.Hardware;

namespace TrexController
{
    /// <summary>
    /// Pulse width modulation frequency of the dual H bridge.
    /// </summary>
    public enum PwmFrequency : byte
    {
        /// <summary>
        /// 31250Hz – Silent but many motors will have poor torque and can overheat.
        /// </summary>
        Hz31250 = 1,
        /// <summary>
        /// 3906Hz – Not recommended, high pitch noise and poor torque.
        /// </summary>
        Hz3906 = 2,
        /// <summary>
        /// 977Hz – Not recommended, too much noise.
        /// </summary>
        Hz977 = 3,
        /// <summary>
        /// 488Hz – Not recommended, too much noise.
        /// </summary>
        Hz488 = 4,
        /// <summary>
        /// 244Hz – Not recommended, too much noise.
        /// </summary>
        Hz244 = 5,
        /// <summary>
        /// 122Hz – Default setting – Good torque, low noise.
        /// </summary>
        Hz122 = 6,
        /// <summary>
        /// 31Hz – Best torque but more vibration.
        /// </summary>
        Hz31 = 7
    }

    public class Trex
    {
        private const int CommandStartByte = 0;
        private const int CommandPwmFrequency = 1;
        private const int CommandLeftHi = 2;
        private const int CommandLeftLo = 3;
        private const int CommandLeftBrake = 4;
        private const int CommandRightHi = 5;
        private const int CommandRightLo = 6;
        private const int CommandRightBrake = 7;
        private const int CommandServo0Hi = 8;
        private const int CommandServo0Lo = 9;
        private const int CommandServo1Hi = 10;
        private const int CommandServo1Lo = 11;
        private const int CommandServo2Hi = 12;
        private const int CommandServo2Lo = 13;
        private const int CommandServo3Hi = 14;
        private const int CommandServo3Lo = 15;
        private const int CommandServo4Hi = 16;
        private const int CommandServo4Lo = 17;
        private const int CommandServo5Hi = 18;
        private const int CommandServo5Lo = 19;
        private const int CommandDevibrate = 20;
        private const int CommandImpactSensitivityHi = 21;
        private const int CommandImpactSensitivityLo = 22;
        private const int CommandLowBatteryHi = 23;
        private const int CommandLowBatteryLo = 24;
        private const int CommandI2cAddress = 25;
        private const int CommandClockFrequency = 26;

        private const int ClockFrequency100 = 0;
        private const int ClockFrequency400 = 1;
        private const byte BrakeOff = 0;
        private const byte BrakeOn = 1;

        /// <summary>
        /// Default pulse width modulation frequency of the dual H bridge.
        /// </summary>
        public const PwmFrequency DefaultPwmFrequency = PwmFrequency.Hz122;
        /// <summary>
        /// Maximum motor speed raw value. Use negative value for a reverse direction.
        /// </summary>
        public const short MaximumMotorSpeed = 255;
        /// <summary>
        /// Default I²C address.
        /// </summary>
        public const byte DefaultAddress = 0x07;
        /// <summary>
        /// Default accelerometer de-vibrate time in milliseconds. 
        /// </summary>
        public const ushort DefaultDevibrate = 100;
        /// <summary>
        /// Default impact sensitivity for accelerometer readings.
        /// </summary>
        public const short DefaultImpactSensitivity = 50;

        private I2CDevice _controller;

        private const int CommandLength = 27;
        private byte[] _commandBuffer;
        private I2CDevice.I2CTransaction[] _commandTransaction;

        private const int StatusLength = 24;
        private byte[] _statusBuffer;
        private I2CDevice.I2CTransaction[] _statusTransaction;

        private int _i2cTimeout = Timeout.Infinite;

        /// <summary>
        /// Initializes a new instance of the <see cref="Trex"/> class.
        /// </summary>
        /// <param name="address">I²C address of the controller.</param>
        public Trex(byte address = DefaultAddress)
        {
            _commandBuffer = new byte[CommandLength];
            _statusBuffer = new byte[StatusLength];

            _commandBuffer[CommandStartByte] = 0x0F;
            _commandBuffer[CommandPwmFrequency] = (byte)DefaultPwmFrequency;
            _commandBuffer[CommandDevibrate] = (byte)(DefaultDevibrate >> 1);
            _commandBuffer[CommandI2cAddress] = address;

            _controller = new I2CDevice(new I2CDevice.Configuration(address, DefaultI2cFrquency));

            _commandTransaction = new I2CDevice.I2CTransaction[] { I2CDevice.CreateWriteTransaction(_commandBuffer) };
            _statusTransaction = new I2CDevice.I2CTransaction[] { I2CDevice.CreateReadTransaction(_statusBuffer) };
        }

        #region Command

        /// <summary>
        /// Gets or sets the pulse width modulation frequency of the dual H bridge.
        /// </summary>
        /// <remarks>
        /// Many smaller motors cannot work efficiently at high frequencies because their inductive reactance increases with frequency and limits the flow of current.
        /// </remarks>
        public PwmFrequency PwmFrequency
        {
            get { return (PwmFrequency)_commandBuffer[CommandPwmFrequency]; }
            set { _commandBuffer[CommandPwmFrequency] = (byte)value; WriteBuffer(); }
        }

        /// <summary>
        /// Gets or sets the raw speed value of the left motor.
        /// </summary>
        /// <value>
        /// This is a value from +<see cref="MaximumMotorSpeed"/> to -<see cref="MaximumMotorSpeed"/>. Negative values indicate a reverse direction.
        /// </value>
        /// <remarks>
        /// In brake mode the motor speed controls braking.
        /// </remarks>
        public short LeftMotorSpeed
        {
            get { return GetShort(_commandBuffer, CommandLeftHi, CommandLeftLo); }
            set { SetShort(_commandBuffer, CommandLeftHi, CommandLeftLo, value); WriteBuffer(); }
        }
        /// <summary>
        /// Gets or sets the raw speed value of the right motor.
        /// </summary>
        /// <value>
        /// This is a value from +<see cref="MaximumMotorSpeed"/> to -<see cref="MaximumMotorSpeed"/>. Negative values indicate a reverse direction.
        /// </value>
        /// <remarks>
        /// In brake mode the motor speed controls braking.
        /// </remarks>
        public short RightMotorSpeed
        {
            get { return GetShort(_commandBuffer, CommandRightHi, CommandRightLo); }
            set { SetShort(_commandBuffer, CommandRightHi, CommandRightLo, value); WriteBuffer(); }
        }

        /// <summary>
        /// Sets the raw speed values of left and right motors simultaneously while turning electronic braking off.
        /// </summary>
        /// <param name="left">The raw speed value of the left motor.</param>
        /// <param name="right">The raw speed value of the right motor.</param>
        /// <remarks>
        /// The values are from +<see cref="MaximumMotorSpeed"/> to -<see cref="MaximumMotorSpeed"/>. Negative values indicate a reverse direction.
        /// </remarks>
        public void SetMotorsSpeed(short left, short right)
        {
            _commandBuffer[CommandLeftBrake] = BrakeOff;
            _commandBuffer[CommandRightBrake] = BrakeOff;
            SetShort(_commandBuffer, CommandLeftHi, CommandLeftLo, left);
            SetShort(_commandBuffer, CommandRightHi, CommandRightLo, right);
            WriteBuffer();   
        }
        /// <summary>
        /// Sets the relative speed of left and right motors simultaneously while turning electronic braking off.
        /// </summary>
        /// <param name="left">The relative speed of the left motor.</param>
        /// <param name="right">The relative speed of the right motor.</param>
        /// <remarks>
        /// The values are from +1.0 to -1.0. Negative values indicate a reverse direction.
        /// </remarks>
        public void SetMotorsSpeed(float left, float right)
        {
            float leftRaw = left * MaximumMotorSpeed;
            float rightRaw = right * MaximumMotorSpeed;

            SetMotorsSpeed((short)leftRaw, (short)rightRaw);
        }

        /// <summary>
        /// Gets or sets a value indicating whether eletronic braking is turned on the left motor.
        /// </summary>
        /// <remarks>
        /// If true, non-zero electronic braking occurs. In brake mode the motor speed controls braking.
        /// Negative speed values are treated as positive values when braking so that a motor speed of -<see cref="MaximumMotorSpeed"/> or +<see cref="MaximumMotorSpeed"/> will both equal 100% brake.
        /// </remarks>
        public bool IsLeftMotorBrakeOn
        {
            get { return _commandBuffer[CommandLeftBrake] != BrakeOff; }
            set { _commandBuffer[CommandLeftBrake] = value ? BrakeOn : BrakeOff; WriteBuffer(); }
        }
        /// <summary>
        /// Gets or sets a value indicating whether eletronic braking is turned on the right motor.
        /// </summary>
        /// <remarks>
        /// If true, non-zero electronic braking occurs. In brake mode the motor speed controls braking.
        /// Negative speed values are treated as positive values when braking so that a motor speed of -<see cref="MaximumMotorSpeed"/> or +<see cref="MaximumMotorSpeed"/> will both equal 100% brake.
        /// </remarks>
        public bool IsRightMotorBrakeOn
        {
            get { return _commandBuffer[CommandRightBrake] != BrakeOff; }
            set { _commandBuffer[CommandRightBrake] = value ? BrakeOn : BrakeOff; WriteBuffer(); }
        }

        /// <summary>
        /// Turns on the electronic braking and sets the raw speed values of left and right motors simultaneously.
        /// </summary>
        /// <param name="left">The raw speed value of the left motor.</param>
        /// <param name="right">The raw speed value of the right motor.</param>
        /// <remarks>
        /// In brake mode the motor speed controls braking.
        /// Negative speed values are treated as positive values when braking so that a motor speed of -<see cref="MaximumMotorSpeed"/> or +<see cref="MaximumMotorSpeed"/> will both equal 100% brake.
        /// </remarks>
        public void SetMotorsBrake(short left, short right)
        {
            _commandBuffer[CommandLeftBrake] = BrakeOn;
            _commandBuffer[CommandRightBrake] = BrakeOn;
            SetShort(_commandBuffer, CommandLeftHi, CommandLeftLo, left);
            SetShort(_commandBuffer, CommandRightHi, CommandRightLo, right);
            WriteBuffer();
        }
        /// <summary>
        /// Turns on the electronic braking and sets the relative speed of left and right motors simultaneously.
        /// </summary>
        /// <param name="left">The relative speed of the left motor.</param>
        /// <param name="right">The relative speed of the right motor.</param>
        /// <remarks>
        /// Negative speed values are treated as positive values when braking so that a motor speed of -1.0 or +1.0 will both equal 100% brake.
        /// </remarks>
        public void SetMotorsBrake(float left, float right)
        {
            float leftRaw = left * MaximumMotorSpeed;
            float rightRaw = right * MaximumMotorSpeed;

            SetMotorsBrake((short)leftRaw, (short)rightRaw);
        }

        /// <summary>
        /// Gets or sets servo 0 position.
        /// </summary>
        /// <value>
        /// The value is a pulse width in microseconds.
        /// </value>
        /// <remarks>
        /// A value of 1500 is equal to a pulse with a width of 1500 microseconds which will centre the servo.
        /// Typically the servo position should be a value between 1000 and 2000 although it will vary depending on the servos used.
        /// Negative values will move the servo the same as positive values except the sense of direction will be reversed.
        /// A value of 0 indicates no servo connected and no control pulses will be sent to that pin.
        /// </remarks>
        public short ServoPosition0
        {
            get { return GetShort(_commandBuffer, CommandServo0Hi, CommandServo0Lo); }
            set { SetShort(_commandBuffer, CommandServo0Hi, CommandServo0Lo, value); WriteBuffer(); }
        }
        /// <summary>
        /// Gets or sets servo 1 position.
        /// </summary>
        /// <value>
        /// The value is a pulse width in microseconds.
        /// </value>
        /// <remarks>
        /// A value of 1500 is equal to a pulse with a width of 1500 microseconds which will centre the servo.
        /// Typically the servo position should be a value between 1000 and 2000 although it will vary depending on the servos used.
        /// Negative values will move the servo the same as positive values except the sense of direction will be reversed.
        /// A value of 0 indicates no servo connected and no control pulses will be sent to that pin.
        /// </remarks>
        public short ServoPosition1
        {
            get { return GetShort(_commandBuffer, CommandServo1Hi, CommandServo1Lo); }
            set { SetShort(_commandBuffer, CommandServo1Hi, CommandServo1Lo, value); WriteBuffer(); }
        }
        /// <summary>
        /// Gets or sets servo 2 position.
        /// </summary>
        /// <value>
        /// The value is a pulse width in microseconds.
        /// </value>
        /// <remarks>
        /// A value of 1500 is equal to a pulse with a width of 1500 microseconds which will centre the servo.
        /// Typically the servo position should be a value between 1000 and 2000 although it will vary depending on the servos used.
        /// Negative values will move the servo the same as positive values except the sense of direction will be reversed.
        /// A value of 0 indicates no servo connected and no control pulses will be sent to that pin.
        /// </remarks>
        public short ServoPosition2
        {
            get { return GetShort(_commandBuffer, CommandServo2Hi, CommandServo2Lo); }
            set { SetShort(_commandBuffer, CommandServo2Hi, CommandServo2Lo, value); WriteBuffer(); }
        }
        /// <summary>
        /// Gets or sets servo 3 position.
        /// </summary>
        /// <value>
        /// The value is a pulse width in microseconds.
        /// </value>
        /// <remarks>
        /// A value of 1500 is equal to a pulse with a width of 1500 microseconds which will centre the servo.
        /// Typically the servo position should be a value between 1000 and 2000 although it will vary depending on the servos used.
        /// Negative values will move the servo the same as positive values except the sense of direction will be reversed.
        /// A value of 0 indicates no servo connected and no control pulses will be sent to that pin.
        /// </remarks>
        public short ServoPosition3
        {
            get { return GetShort(_commandBuffer, CommandServo3Hi, CommandServo3Lo); }
            set { SetShort(_commandBuffer, CommandServo3Hi, CommandServo3Lo, value); WriteBuffer(); }
        }
        /// <summary>
        /// Gets or sets servo 4 position.
        /// </summary>
        /// <value>
        /// The value is a pulse width in microseconds.
        /// </value>
        /// <remarks>
        /// A value of 1500 is equal to a pulse with a width of 1500 microseconds which will centre the servo.
        /// Typically the servo position should be a value between 1000 and 2000 although it will vary depending on the servos used.
        /// Negative values will move the servo the same as positive values except the sense of direction will be reversed.
        /// A value of 0 indicates no servo connected and no control pulses will be sent to that pin.
        /// </remarks>
        public short ServoPosition4
        {
            get { return GetShort(_commandBuffer, CommandServo4Hi, CommandServo4Lo); }
            set { SetShort(_commandBuffer, CommandServo4Hi, CommandServo4Lo, value); WriteBuffer(); }
        }
        /// <summary>
        /// Gets or sets servo 5 position.
        /// </summary>
        /// <value>
        /// The value is a pulse width in microseconds.
        /// </value>
        /// <remarks>
        /// A value of 1500 is equal to a pulse with a width of 1500 microseconds which will centre the servo.
        /// Typically the servo position should be a value between 1000 and 2000 although it will vary depending on the servos used.
        /// Negative values will move the servo the same as positive values except the sense of direction will be reversed.
        /// A value of 0 indicates no servo connected and no control pulses will be sent to that pin.
        /// </remarks>
        public short ServoPosition5
        {
            get { return GetShort(_commandBuffer, CommandServo5Hi, CommandServo5Lo); }
            set { SetShort(_commandBuffer, CommandServo5Hi, CommandServo5Lo, value); WriteBuffer(); }
        }

        /// <summary>
        /// Sets servo positions simultaneously.
        /// </summary>
        /// <param name="position0">Servo 0 position.</param>
        /// <param name="position1">Servo 1 position.</param>
        /// <remarks>
        /// The position value is a pulse width in microseconds. A value of 1500 is equal to a pulse with a width of 1500 microseconds which will centre the servo.
        /// Typically the servo position should be a value between 1000 and 2000 although it will vary depending on the servos used.
        /// Negative values will move the servo the same as positive values except the sense of direction will be reversed.
        /// A value of 0 indicates no servo connected and no control pulses will be sent to that pin.
        /// </remarks>
        public void SetServosPosition(short position0, short position1)
        {
            SetShort(_commandBuffer, CommandServo0Hi, CommandServo0Lo, position0);
            SetShort(_commandBuffer, CommandServo1Hi, CommandServo1Lo, position1);
            WriteBuffer();
        }
        /// <summary>
        /// Sets servo positions simultaneously.
        /// </summary>
        /// <param name="position0">Servo 0 position.</param>
        /// <param name="position1">Servo 1 position.</param>
        /// <param name="position2">Servo 2 position.</param>
        /// <remarks>
        /// The position value is a pulse width in microseconds. A value of 1500 is equal to a pulse with a width of 1500 microseconds which will centre the servo.
        /// Typically the servo position should be a value between 1000 and 2000 although it will vary depending on the servos used.
        /// Negative values will move the servo the same as positive values except the sense of direction will be reversed.
        /// A value of 0 indicates no servo connected and no control pulses will be sent to that pin.
        /// </remarks>
        public void SetServosPosition(short position0, short position1, short position2)
        {
            SetShort(_commandBuffer, CommandServo0Hi, CommandServo0Lo, position0);
            SetShort(_commandBuffer, CommandServo1Hi, CommandServo1Lo, position1);
            SetShort(_commandBuffer, CommandServo2Hi, CommandServo2Lo, position2);
            WriteBuffer();
        }
        /// <summary>
        /// Sets servo positions simultaneously.
        /// </summary>
        /// <param name="position0">Servo 0 position.</param>
        /// <param name="position1">Servo 1 position.</param>
        /// <param name="position2">Servo 2 position.</param>
        /// <param name="position3">Servo 3 position.</param>
        /// <remarks>
        /// The position value is a pulse width in microseconds. A value of 1500 is equal to a pulse with a width of 1500 microseconds which will centre the servo.
        /// Typically the servo position should be a value between 1000 and 2000 although it will vary depending on the servos used.
        /// Negative values will move the servo the same as positive values except the sense of direction will be reversed.
        /// A value of 0 indicates no servo connected and no control pulses will be sent to that pin.
        /// </remarks>
        public void SetServosPosition(short position0, short position1, short position2, short position3)
        {
            SetShort(_commandBuffer, CommandServo0Hi, CommandServo0Lo, position0);
            SetShort(_commandBuffer, CommandServo1Hi, CommandServo1Lo, position1);
            SetShort(_commandBuffer, CommandServo2Hi, CommandServo2Lo, position2);
            SetShort(_commandBuffer, CommandServo3Hi, CommandServo3Lo, position3);
            WriteBuffer();
        }
        /// <summary>
        /// Sets servo positions simultaneously.
        /// </summary>
        /// <param name="position0">Servo 0 position.</param>
        /// <param name="position1">Servo 1 position.</param>
        /// <param name="position2">Servo 2 position.</param>
        /// <param name="position3">Servo 3 position.</param>
        /// <param name="position4">Servo 4 position.</param>
        /// <remarks>
        /// The position value is a pulse width in microseconds. A value of 1500 is equal to a pulse with a width of 1500 microseconds which will centre the servo.
        /// Typically the servo position should be a value between 1000 and 2000 although it will vary depending on the servos used.
        /// Negative values will move the servo the same as positive values except the sense of direction will be reversed.
        /// A value of 0 indicates no servo connected and no control pulses will be sent to that pin.
        /// </remarks>
        public void SetServosPosition(short position0, short position1, short position2, short position3, short position4)
        {
            SetShort(_commandBuffer, CommandServo0Hi, CommandServo0Lo, position0);
            SetShort(_commandBuffer, CommandServo1Hi, CommandServo1Lo, position1);
            SetShort(_commandBuffer, CommandServo2Hi, CommandServo2Lo, position2);
            SetShort(_commandBuffer, CommandServo3Hi, CommandServo3Lo, position3);
            SetShort(_commandBuffer, CommandServo4Hi, CommandServo4Lo, position4);
            WriteBuffer();
        }
        /// <summary>
        /// Sets servo positions simultaneously.
        /// </summary>
        /// <param name="position0">Servo 0 position.</param>
        /// <param name="position1">Servo 1 position.</param>
        /// <param name="position2">Servo 2 position.</param>
        /// <param name="position3">Servo 3 position.</param>
        /// <param name="position4">Servo 4 position.</param>
        /// <param name="position5">Servo 5 position.</param>
        /// <remarks>
        /// The position value is a pulse width in microseconds. A value of 1500 is equal to a pulse with a width of 1500 microseconds which will centre the servo.
        /// Typically the servo position should be a value between 1000 and 2000 although it will vary depending on the servos used.
        /// Negative values will move the servo the same as positive values except the sense of direction will be reversed.
        /// A value of 0 indicates no servo connected and no control pulses will be sent to that pin.
        /// </remarks>
        public void SetServosPosition(short position0, short position1, short position2, short position3, short position4, short position5)
        {
            SetShort(_commandBuffer, CommandServo0Hi, CommandServo0Lo, position0);
            SetShort(_commandBuffer, CommandServo1Hi, CommandServo1Lo, position1);
            SetShort(_commandBuffer, CommandServo2Hi, CommandServo2Lo, position2);
            SetShort(_commandBuffer, CommandServo3Hi, CommandServo3Lo, position3);
            SetShort(_commandBuffer, CommandServo4Hi, CommandServo4Lo, position4);
            SetShort(_commandBuffer, CommandServo5Hi, CommandServo5Lo, position5);
            WriteBuffer();
        }

        /// <summary>
        /// Gets or sets the accelerometer de-vibrate time in milliseconds.
        /// </summary>
        /// <remarks>
        /// After an impact occurs the chassis may continue to vibrate for a short time and this could lead to false triggering.
        /// The de-vibrate variable sets a time period where impact sensing is temporarily disabled.
        /// </remarks>
        public ushort Devibrate
        {
            get { return (ushort)(_commandBuffer[CommandDevibrate] << 1); }
            set { _commandBuffer[CommandDevibrate] = (byte)(value >> 1); WriteBuffer(); }
        }
        /// <summary>
        /// Gets or sets the impact sensitivity for accelerometer readings.
        /// </summary>
        /// <value>
        /// Values greater than 0 are used to change the sensitivity setting. 
        /// If the value reads zero, refer to the <see cref="DefaultImpactSensitivity"/>.
        /// </value>
        /// <remarks>
        /// There is always acceleration and vibration when a robot moves. 
        /// The sample code looks for sudden changes in accelerometer readings over a 2 milliseconds period to indicate an impact has occurred.
        /// Adjust the sensitivity to prevent false triggering due to vibration or rough terrain.
        /// </remarks>
        public short ImpactSensitivity
        {
            get { return GetShort(_commandBuffer, CommandImpactSensitivityHi, CommandImpactSensitivityLo); }
            set { SetShort(_commandBuffer, CommandImpactSensitivityHi, CommandImpactSensitivityLo, value); WriteBuffer(); }
        }

        /// <summary>
        /// Gets or sets the low battery threshold in Volts.
        /// </summary>
        /// <value>
        /// A value between 5.5 and 30 will set the minimum safe voltage.
        /// </value>
        /// <remarks>
        /// Some batteries can be damaged if their voltage falls too low. The T’REX controller will automatically shut down if the battery voltage is too low.
        /// By selecting a value higher than the battery voltage you can force a shut-down.
        /// </remarks>
        public float LowBateryVoltage
        {
            get { return GetShort(_commandBuffer, CommandLowBatteryHi, CommandLowBatteryLo) / 100f; }
            set { SetShort(_commandBuffer, CommandLowBatteryHi, CommandLowBatteryLo, (short)(value * 100f)); WriteBuffer(); }
        }

        /// <summary>
        /// Gets or sets the I²C address of the controller.
        /// </summary>
        /// <remarks>
        /// The address is stored in EEPROM memory so it is not forgotten when the power is turned off.
        /// </remarks>
        public byte I2cAddress
        {
            get { return _commandBuffer[CommandI2cAddress]; }
            set
            {
                _commandBuffer[CommandI2cAddress] = value;
                WriteBuffer();
                _controller.Config = new I2CDevice.Configuration(value, _controller.Config.Address);
            }
        }
        /// <summary>
        /// Gets or sets the I²C clock frequency. 
        /// </summary>
        /// <value>
        /// true for 400 kHz, false for 100 kHz.
        /// </value>
        /// <remarks>
        /// When power is first applied or the controller is reset then the I²C clock frequency will default to 100 kHz.
        /// </remarks>
        public bool IsI2cHighSpeed
        {
            get { return _commandBuffer[CommandClockFrequency] != 0; }
            set
            {
                _commandBuffer[CommandClockFrequency] = (byte)(value ? ClockFrequency400 : ClockFrequency100);
                WriteBuffer();
                _controller.Config = new I2CDevice.Configuration(_controller.Config.Address, value ? 400 : 100);
            }
        }

        /// <summary>
        /// Sets the I²C address of the controller and clock frequency.
        /// </summary>
        /// <param name="address">The I²C address of the controller.</param>
        /// <param name="highSpeed">The I²C clock frequency.</param>
        public void SetI2cConfiguration(byte address, bool highSpeed)
        {
            _commandBuffer[CommandI2cAddress] = address;
            _commandBuffer[CommandClockFrequency] = (byte)(highSpeed ? ClockFrequency400 : ClockFrequency100);
            WriteBuffer();
            _controller.Config = new I2CDevice.Configuration(address, highSpeed ? 400 : 100);
        }

        #endregion



        /// <summary>
        /// Gets or sets the timeout in milliseconds for I²C communication with the controller.
        /// </summary>
        public int I2cTimeout
        {
            get { return _i2cTimeout; }
            set { _i2cTimeout = value; }
        }

        private void WriteBuffer()
        {
            _controller.Execute(_commandTransaction, _i2cTimeout);
        }

        private static short GetShort(byte[] buffer, int indexHigh, int indexLow)
        {
            return (short)(ushort)((buffer[indexHigh] << 8) | buffer[indexLow]);
        }
        private static void SetShort(byte[] buffer, int indexHigh, int indexLow, short value)
        {
            uint unsignedValue = (uint)value;
            buffer[indexLow] = (byte)unsignedValue;
            buffer[indexHigh] = (byte)(unsignedValue >> 8);
        }

    }
}
