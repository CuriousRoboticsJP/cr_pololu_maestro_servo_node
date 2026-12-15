#include "maestro_device.h"

#include <algorithm>
#include <chrono>
#include <thread>
#include <vector>

MaestroDevice::MaestroDevice() : USB_Device()
{
}

MaestroDevice *MaestroDevice::Open(MaestroDevice::ProductID productID, const char *serial)
{
    // check for supported product
    MaestroDevice *maestroDevice = new MaestroDevice();
    if (MaestroDevice::ProductID::Maestro_6ch == productID)
    {
        maestroDevice->productID = productID;
        maestroDevice->servoCount = 6;
    }
    else
    {
        printf("[Maestro] Only the 6ch Micro Maestro is supported by this library!\n");
        delete maestroDevice;
        return NULL;
    }

    // open the connection
    USB_Device *usbDevice = (USB_Device *)maestroDevice;
    if (!usbDevice->Open(MaestroDevice::VendorID, (u_int16_t)productID, serial))
    {
        delete maestroDevice;
        return NULL;
    }

    // load parameters
    maestroDevice->servoMin = 992;
    maestroDevice->servoMax = 2000;

    // initialize the device
    maestroDevice->ResetErrors();
    maestroDevice->InitializeServos();

    return maestroDevice;
}

bool MaestroDevice::InitializeServos()
{
    printf("[Maestro] Reinitializing device ...\n");
    auto ret_val = this->ControlTransfer(0x40, MaestroProtocol::REQUEST_REINITIALIZE, 0, 0);
    std::this_thread::sleep_for(std::chrono::seconds(2));
    return ret_val;
}

bool MaestroDevice::SetPosition(uint8_t servo, uint16_t position)
{
    if(!this->ControlTransfer(0x40, MaestroProtocol::REQUEST_SET_TARGET, position, servo))
    {
        printf("[Maestro] Failed set servo=%u position=%u\n", servo, position);
        return false;
    }

    return true;
}

bool MaestroDevice::GetServoStatus(MaestroProtocol::ServoStatus *servoStatus)
{
    const int servoDataSize = sizeof(MaestroProtocol::MaestroVariables) + (this->GetServoCount() * sizeof(MaestroProtocol::ServoStatus));
    std::vector<uint8_t> buffer(servoDataSize);
    uint8_t *data = buffer.data();
    bool ret = this->DataTransfer(0xC0, MaestroProtocol::REQUEST_GET_VARIABLES, data, servoDataSize);
    if (ret)
    {
        for (auto i = 0; i < this->GetServoCount(); i++)
        {
            servoStatus[i] = *(MaestroProtocol::ServoStatus*)(data + sizeof(MaestroProtocol::MaestroVariables) + sizeof(MaestroProtocol::ServoStatus) * i);
        }
    }

    return ret;
}

bool MaestroDevice::ResetErrors()
{
    printf("[Maestro] Resetting errors ...\n");
    return this->ControlTransfer(0x40, MaestroProtocol::REQUEST_CLEAR_ERRORS, 0, 0);
}

double MaestroDevice::ConvertToJointPosition(uint16_t position)
{
    // position is in quarter-microseconds; use floating point so the result is not truncated to 0 or 1
    const double pulse = position / 4.0;
    return std::max(pulse - this->servoMin, 0.0) / static_cast<double>(this->servoMax - this->servoMin);
}

uint16_t MaestroDevice::ConvertToPWMPosition(double position)
{
    // keep commands inside the configured pulse range (0.0 = servoMin, 1.0 = servoMax)
    position = std::clamp(position, 0.0, 1.0);
    return 4 * (position * (this->servoMax - this->servoMin) + this->servoMin);
}
