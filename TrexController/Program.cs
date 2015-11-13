using System;
using System.Threading;
using Microsoft.SPOT;
using Microsoft.SPOT.Hardware;
using Trex = Dagu.RobotControllers.TrexController;

namespace TrexController
{
    public class Program
    {
        private static Trex Dagu4WD;

        public static void Main()
        {
            InterruptPort ir = new InterruptPort((Cpu.Pin)46, false, Port.ResistorMode.Disabled, Port.InterruptMode.InterruptEdgeBoth);
            ir.OnInterrupt += OnInfraredInterrupt;

            Dagu4WD = new Trex();

            Debug.Print("Ready!");
            Thread.CurrentThread.Suspend();
        }

        private static int SpeedStep;
        private static int RotateStep;
        private static bool HandOpen;
        private static bool HandDown;
        private static void OnInfraButtonPressed(InfraButton button)
        {
            switch (button)
            {
                case InfraButton.Power:
                    Dagu4WD.SetMotorsBrake(0, 0);
                    break;

                case InfraButton.ChannelUp:
                    SpeedStep = System.Math.Min(SpeedStep + 1, 4);
                    Dagu4WD.SetMotorsSpeed((short)(SpeedStep * (Trex.MaximumMotorSpeed / 4)), (short)(SpeedStep * (Trex.MaximumMotorSpeed / 4)));
                    break;

                case InfraButton.ChannelDown:
                    SpeedStep = System.Math.Max(SpeedStep - 1, -4);
                    Dagu4WD.SetMotorsSpeed((short)(SpeedStep * (Trex.MaximumMotorSpeed / 4)), (short)(SpeedStep * (Trex.MaximumMotorSpeed / 4)));
                    break;

                case InfraButton.Mute:
                    HandDown = !HandDown;
                    Dagu4WD.ServoPosition0 = (short)(1500 + (HandDown ? 100 : -1450));
                    break;

                case InfraButton.VolumeLeft:
                    Dagu4WD.SetMotorsSpeed((short)(SpeedStep * (Trex.MaximumMotorSpeed / 4)), (short)(SpeedStep * (Trex.MaximumMotorSpeed / 8)));
                    break;

                case InfraButton.VolumeRight:
                    Dagu4WD.SetMotorsSpeed((short)(SpeedStep * (Trex.MaximumMotorSpeed / 8)), (short)(SpeedStep * (Trex.MaximumMotorSpeed / 4)));
                    break;

                case InfraButton.AvTv:
                    HandOpen = !HandOpen;
                    Dagu4WD.ServoPosition1 = (short)(1500 + (HandOpen ? 800 : -850));
                    break;

                default:
                    Debug.Print("Unknown button: " + button);
                    break;
            }
        }

        private static short LastEncoderLeft = short.MaxValue;
        private static short LastEncoderRight = short.MaxValue;
        private static void CorrectCourse(double course)
        {
            if (course == 0.0)
            {
                Dagu4WD.SetMotorsBrake(0, 0);
                return;
            }

            short encoderLeft, encoderRight;
            Dagu4WD.GetEncoderCounts(out encoderLeft, out encoderRight);

            int diffLeft = encoderLeft - LastEncoderLeft;
            int diffRight = encoderRight - LastEncoderRight;

            if (diffLeft > 0 && diffRight > 0)
            {

            }

            LastEncoderLeft = encoderLeft;
            LastEncoderRight = encoderRight;
        }

        #region IR driver

        private enum InfraButton : uint
        {
            Power = 12,
            ChannelUp = 32,
            ChannelDown = 33,
            Mute = 13,
            VolumeLeft = 17,
            VolumeRight = 16,
            AvTv = 11
        }

        // http://gadgeteer.codeplex.com/SourceControl/latest#Main/Modules/GHIElectronics/IR Receiver/Software/IR Receiver/IR Receiver_43/IR_Reciever_43.cs

        private static long last_tick, bit_time;
        private static bool new_press, streaming;
        private static uint pattern, shiftBit;
        private static void OnInfraredInterrupt(uint data1, uint data2, DateTime time)
        {
            bit_time = time.Ticks - last_tick;
            last_tick = time.Ticks;

            /* When testing revealed that the togglebit not work reliably with fast key action,
             * hence this is resolved by testing for a bit timeout of 100 ms. This gives better results.*/

            if (bit_time > 1000000) // 100 ms
                new_press = true;
            if (bit_time > 26670)  // 3 * halftime (half_bittime = 889 us)
            {
                bit_time = 0;
                pattern = 0;
                if (data2 == 0)
                {
                    streaming = true;
                    shiftBit = 1;
                    pattern |= shiftBit;
                }
                else
                    streaming = false;
                return;
            }
            if (streaming)
            {
                if (bit_time > 10668)  // = half_bittime * 1.2 (half_bittime = 889 us)
                {
                    if (data2 == 0)
                        shiftBit = 1;
                    else
                        shiftBit = 0;
                    pattern <<= 1;
                    pattern |= shiftBit;
                }
                else
                {
                    if (data2 == 0)
                    {
                        pattern <<= 1;
                        pattern |= shiftBit;
                    }
                }
                if ((pattern & 0x2000) > 0)  // 14 bits
                {
                    if (new_press)
                    {
                        OnInfraButtonPressed((InfraButton)(pattern & 0x3F));
                        new_press = false;
                    }
                    pattern = 0;
                    bit_time = 0;
                    streaming = false;
                }
            }
        }

        #endregion
    }
}
