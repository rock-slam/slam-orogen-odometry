#define BOOST_TEST_MODULE SkidSpeedTest
#include <boost/test/unit_test.hpp>

#include "../tasks/Skid.hpp"

namespace
{
/** Gives the speed calculation wheel samples, without ports and transformer */
class SkidUnderTest : public odometry::Skid
{
public:
    SkidUnderTest() : odometry::Skid("skid")
    {
        leftWheelNames = {"front_left", "rear_left"};
        rightWheelNames = {"front_right", "rear_right"};
        wheelRadius = 0.2;
        lastMovingSpeed = 0.0;
        actuatorUpdated = false;
    }

    double speedFor(double left, double right)
    {
        currentActuatorSample.names = {"front_left", "rear_left", "front_right", "rear_right"};
        currentActuatorSample.elements = {base::JointState::Speed(left), base::JointState::Speed(left),
                                          base::JointState::Speed(right), base::JointState::Speed(right)};
        actuatorUpdated = true;
        return getMovingSpeed();
    }
};
}

BOOST_AUTO_TEST_CASE(speed_is_the_mean_of_the_wheels)
{
    SkidUnderTest skid;
    BOOST_CHECK_CLOSE(skid.speedFor(1.0, 2.0), 0.3, 1e-4);
}

BOOST_AUTO_TEST_CASE(speed_does_not_depend_on_the_previous_samples)
{
    SkidUnderTest skid;
    for (int i = 0; i < 10; i++)
        BOOST_CHECK_CLOSE(skid.speedFor(1.0, 1.0), 0.2, 1e-4);
    BOOST_CHECK_SMALL(skid.speedFor(0.0, 0.0), 1e-9);
}
