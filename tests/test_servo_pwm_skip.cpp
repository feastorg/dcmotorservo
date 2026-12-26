// #32: setPWMSkip() moves the PID's output limits with the skip, whichever of
// setPWMSkip() and setMaxPWM() is called last.
#include <DCMotorServo.h>

#include "test_support.h"

// The drive for a large error, with the PID saturated.
static int16_t fullDrive(void (*configure)(DCMotorServo *), long target)
{
  resetFakes();
  DCMotorServo *servo = new DCMotorServo(fakeMotorWrite, fakeMotorBrake, fakeEncoderRead, fakeEncoderWrite);
  servo->setPIDTunings(1, 0, 0);
  configure(servo);
  servo->moveTo(target);
  for (int i = 0; i < 200; i++)
  {
    fake_millis += 1;
    servo->run();
  }
  delete servo;
  return fake_motor_speed;
}

int main()
{
  auto skipOnly = [](DCMotorServo *s) { s->setPWMSkip(10); };
  CHECK(fullDrive(skipOnly, 100000) == 255);
  CHECK(fullDrive(skipOnly, -100000) == -255);

  CHECK(fullDrive([](DCMotorServo *s) { s->setMaxPWM(150); s->setPWMSkip(10); }, 100000) == 150);
  CHECK(fullDrive([](DCMotorServo *s) { s->setPWMSkip(10); s->setMaxPWM(150); }, 100000) == 150);

  return test_failures ? 1 : 0;
}
