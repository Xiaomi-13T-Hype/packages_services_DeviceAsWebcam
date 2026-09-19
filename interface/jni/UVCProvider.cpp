/*
 * Copyright (C) 2023 The Android Open Source Project
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#define LOG_TAG "UVCProvider"
//#define LOG_NDEBUG 0

#include <jni.h>
#include <fstream>
#include <iostream>
#include <utility>
#include <vector>

#include <glob.h>
#include <linux/usb/g_uvc.h>
#include <linux/usb/video.h>
#include <sys/epoll.h>
#include <sys/inotify.h>
#include <sys/mman.h>
#include <unistd.h>

#include <DeviceAsWebcamNative.h>
#include <SdkFrameProvider.h>

// UVC 1.5 streaming control size (48 bytes) vs UVC 1.1 (34 bytes).
// Linux hosts with UVC 1.5 drivers expect 48-byte probe/commit responses.
#define UVC_STREAMING_CONTROL_SIZE_V15 48

#include <UVCProvider.h>
#include <Utils.h>
#include <android-base/properties.h>
#include <log/log.h>

using android::base::GetUintProperty;

constexpr int MAX_EVENTS = 10;
constexpr uint32_t NUM_BUFFERS_ALLOC = 4;
constexpr uint32_t USB_PAYLOAD_TRANSFER_SIZE = 3072;
constexpr char kDeviceGlobPattern[] = "/dev/video*";
constexpr char kUsbPayloadTransferSizeProperty[] = "vendor.usb.uvc.payload_transfer_size";

// Taken from UVC UAPI. The kernel handles mapping these back to actual USB interfaces set up by the
// UVC gadget function.
constexpr uint32_t CONTROL_INTERFACE_IDX = 0;
constexpr uint32_t STREAMING_INTERFACE_IDX = 1;

constexpr uint32_t FRAME_INTERVAL_NUM = 10'000'000;

namespace android {
namespace webcam {

Status EpollW::init() {
    int fd = epoll_create1(EPOLL_CLOEXEC);
    if (fd < 0) {
        ALOGE("%s epoll_create failed: %s", __FUNCTION__, strerror(errno));
        return Status::ERROR;
    }
    mEpollFd.reset(fd);
    return Status::OK;
}

Status EpollW::add(int fd, uint32_t eventsIn) {
    struct epoll_event event {};
    event.data.fd = fd;
    event.events = eventsIn;
    if (epoll_ctl(mEpollFd.get(), EPOLL_CTL_ADD, fd, &event) != 0) {
        ALOGE("%s Epoll_ctl ADD failed %s \n", __FUNCTION__, strerror(errno));
        return Status::ERROR;
    }
    return Status::OK;
}

Status EpollW::modify(int fd, uint32_t newEvents) {
    struct epoll_event event {};
    event.data.fd = fd;
    event.events = newEvents;
    // TODO(b/267794640): Could we use CTL_MOD instead with UVC, reliably.
    if (epoll_ctl(mEpollFd.get(), EPOLL_CTL_DEL, fd, &event) != 0) {
        ALOGE("%s Epoll_ctl DEL failed %s \n", __FUNCTION__, strerror(errno));
        return Status::ERROR;
    }
    if (epoll_ctl(mEpollFd.get(), EPOLL_CTL_ADD, fd, &event) != 0) {
        ALOGE("%s Epoll_ctl ADD failed %s \n", __FUNCTION__, strerror(errno));
        return Status::ERROR;
    }
    return Status::OK;
}

Status EpollW::remove(int fd) {
    struct epoll_event event {};
    if (epoll_ctl(mEpollFd.get(), EPOLL_CTL_DEL, fd, &event) != 0) {
        ALOGE("%s Epoll_ctl DEL failed %s \n", __FUNCTION__, strerror(errno));
        return Status::ERROR;
    }
    return Status::OK;
}

Events EpollW::waitForEvents() {
    struct epoll_event events[MAX_EVENTS];
    Events eventsVec;
    int nFds = epoll_wait(mEpollFd.get(), events, MAX_EVENTS, /*msWait for 15 fps*/ 66);

    if (nFds < 0) {
        ALOGE("%s nFds was < 0 %s", __FUNCTION__, strerror(errno));
        return eventsVec;
    }
    for (int i = 0; i < nFds; i++) {
        eventsVec.emplace_back(events[i]);
    }
    return eventsVec;
}

Status UVCProvider::UVCDevice::openV4L2DeviceAndSubscribe(const std::string& videoNode) {
    struct v4l2_capability cap {};
    int fd = open(videoNode.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        ALOGE("%s Couldn't open V4L2 device %s err: %d fd %d, err str %s", __FUNCTION__,
              videoNode.c_str(), errno, fd, strerror(errno));
        return Status::ERROR;
    }

    ALOGI("%s Start to listen to device fd %d", __FUNCTION__, fd);
    mUVCFd.reset(fd);

    // Set up inotify to watch for V4L2 node removal before before setting up anything else.
    int inotifyFd = inotify_init();
    if (inotifyFd < 0) {
        ALOGE("%s: Couldn't create an inotify fd. Error(%d): %s", __FUNCTION__,
              errno, strerror(errno));
        return Status::ERROR;
    }
    mINotifyFd.reset(inotifyFd);
    // Watch for IN_ATTRIB which is returned on link/unlink among other things.
    // As the videoNode is already linked, this should only be called during unlink.
    // NOTE: We don't watch for IN_DELETE_SELF because it isn't triggered when the
    // V4L2 node is removed.
    int ret = inotify_add_watch(inotifyFd, videoNode.c_str(), IN_ATTRIB);
    if (ret < 0) {
        ALOGE("%s: Couldn't add watch for %s. Error(%d): %s", __FUNCTION__, videoNode.c_str(),
              errno, strerror(errno));
        return Status::ERROR;
    }

    memset(&cap, 0, sizeof(cap));

    if (ioctl(mUVCFd.get(), VIDIOC_QUERYCAP, &cap) < 0) {
        ALOGE("%s Couldn't get V4L2 device capabilities fd %d", __FUNCTION__, mUVCFd.get());
        return Status::ERROR;
    }

    // Check that it is indeed a video output device
    if (!(cap.capabilities & V4L2_CAP_VIDEO_OUTPUT)) {
        ALOGE("%s V4L2 device capabilities don't contain video output, caps:  %zu", __FUNCTION__,
              (size_t)cap.capabilities);
        return Status::ERROR;
    }

    mUVCProperties = parseUvcProperties();

    // Subscribe to events
    struct v4l2_event_subscription subscription {};
    std::vector<unsigned long> events = {UVC_EVENT_SETUP, UVC_EVENT_DATA, UVC_EVENT_STREAMON,
                                         UVC_EVENT_STREAMOFF, UVC_EVENT_DISCONNECT};

    for (auto event : events) {
        subscription.type = event;
        if (ioctl(mUVCFd.get(), VIDIOC_SUBSCRIBE_EVENT, &subscription) < 0) {
            ALOGE("%s Couldn't subscribe to V4L2 event %lu error %s", __FUNCTION__, event,
                  strerror(errno));
            return Status::ERROR;
        }
    }
    return Status::OK;
}

static bool isVideoOutputDevice(const char* dev) {
    base::unique_fd fd(open(dev, O_RDWR));
    if (fd.get() < 0) {
        ALOGW("%s Opening V4L2 node %s failed %s", __FUNCTION__, dev, strerror(errno));
        return false;
    }

    struct v4l2_capability capability {};
    int ret = ioctl(fd.get(), VIDIOC_QUERYCAP, &capability);
    if (ret < 0) {
        ALOGV("%s v4l2 QUERYCAP %s failed %s", __FUNCTION__, dev, strerror(errno));
        return false;
    }

    uint32_t caps = capability.capabilities;
    if (caps & V4L2_CAP_DEVICE_CAPS) {
        caps = capability.device_caps;
    }

    if ((caps & V4L2_CAP_VIDEO_OUTPUT) &&
        (strncmp((const char*)capability.driver, "g_uvc", 5) == 0 ||
         strstr((const char*)capability.driver, "uvc") != nullptr)) {
        ALOGI("%s device %s is a UVC gadget VIDEO_OUTPUT device (driver: %s)",
              __FUNCTION__, dev, (const char*)capability.driver);
        return true;
    }
    ALOGV("%s device %s does not match UVC VIDEO_OUTPUT (caps: 0x%x, driver: %s)",
          __FUNCTION__, dev, caps, (const char*)capability.driver);
    return false;
}

void UVCProvider::UVCDevice::getFrameIntervals(ConfigFrame* frame, ConfigFormat* format) {
    uint32_t index = 0;
    while (true) {
        struct v4l2_frmivalenum intervalDesc {};
        intervalDesc.index = index;
        intervalDesc.pixel_format = format->fcc;
        intervalDesc.width = frame->width;
        intervalDesc.height = frame->height;
        int ret = ioctl(mUVCFd.get(), VIDIOC_ENUM_FRAMEINTERVALS, &intervalDesc);
        if (ret != 0) {
            return;
        }
        if (intervalDesc.index != index) {
            ALOGE("%s V4L2 api returned different index %u from expected %u", __FUNCTION__,
                  intervalDesc.index, index);
        }
        uint32_t ival = 0;
        switch (intervalDesc.type) {
            case V4L2_FRMIVAL_TYPE_DISCRETE:
                ival = (intervalDesc.discrete.numerator * FRAME_INTERVAL_NUM) /
                       intervalDesc.discrete.denominator;
                break;
            case V4L2_FRMIVAL_TYPE_STEPWISE:
                // We only take the min here
                ival = intervalDesc.stepwise.min.numerator / intervalDesc.stepwise.min.denominator;
                break;
            default:
                ALOGE("%s frame type %u invalid", __FUNCTION__, intervalDesc.type);
                break;
        }
        frame->intervals.emplace_back(ival);
        index++;
    }
}

void UVCProvider::UVCDevice::getFormatFrames(ConfigFormat* format) {
    uint32_t index = 0;
    while (true) {
        struct v4l2_frmsizeenum frameDesc {};
        frameDesc.index = index;
        frameDesc.pixel_format = format->fcc;
        ALOGI("Getting frames for format index %u", index);
        int ret = ioctl(mUVCFd.get(), VIDIOC_ENUM_FRAMESIZES, &frameDesc);
        if (ret != 0) {
            return;
        }
        if (frameDesc.index != index) {
            ALOGE("%s V4L2 api returned different index %u from expected %u", __FUNCTION__,
                  frameDesc.index, index);
        }
        ConfigFrame configFrame{};
        configFrame.index = index;
        switch (frameDesc.type) {
            case V4L2_FRMSIZE_TYPE_DISCRETE:
                configFrame.width = frameDesc.discrete.width;
                configFrame.height = frameDesc.discrete.height;
                break;
            case V4L2_FRMSIZE_TYPE_STEPWISE:
                // We only take the min here
                configFrame.width = frameDesc.stepwise.min_width;
                configFrame.height = frameDesc.stepwise.min_height;
                break;
            default:
                ALOGE("%s frame type %u invalid", __FUNCTION__, frameDesc.type);
                break;
        }
        getFrameIntervals(&configFrame, format);
        format->frames.emplace_back(configFrame);
        index++;
    }
}

std::vector<ConfigFormat> UVCProvider::UVCDevice::getFormats() {
    std::vector<ConfigFormat> retVal;
    for (uint32_t index = 0; true; ++index) {
        ALOGI("Getting formats for index %u", index);
        struct v4l2_fmtdesc formatDesc {};
        formatDesc.index = index;
        formatDesc.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        int ret = ioctl(mUVCFd.get(), VIDIOC_ENUM_FMT, &formatDesc);
        if (ret != 0) {
            break;
        }
        if (formatDesc.index != index) {
            ALOGE("%s V4L2 api returned different index %u from expected %u", __FUNCTION__,
                  formatDesc.index, index);
        }

        ConfigFormat configFormat{};
        configFormat.formatIndex = formatDesc.index;  // TODO: Double check with jchowdhary@
        configFormat.fcc = formatDesc.pixelformat;
        getFormatFrames(&configFormat);
        retVal.emplace_back(configFormat);
    }

    if (retVal.empty()) {
        ALOGI("%s: Kernel VIDIOC_ENUM_FMT not supported or returned empty, using fallback formats",
              __FUNCTION__);
        // Fallback matching ConfigFS setup
        // Format 1: Uncompressed (YUYV)
        ConfigFormat yuyvFormat{};
        yuyvFormat.formatIndex = 1;
        yuyvFormat.fcc = V4L2_PIX_FMT_YUYV;

        ConfigFrame yuyv360{};
        yuyv360.index = 1;
        yuyv360.width = 640;
        yuyv360.height = 360;
        yuyv360.intervals = {166666, 333333, 666666, 1000000, 5000000};
        yuyvFormat.frames.push_back(yuyv360);

        ConfigFrame yuyv720{};
        yuyv720.index = 2;
        yuyv720.width = 1280;
        yuyv720.height = 720;
        yuyv720.intervals = {166666, 333333, 666666, 1000000, 5000000};
        yuyvFormat.frames.push_back(yuyv720);

        retVal.push_back(yuyvFormat);

        // Format 2: MJPEG
        ConfigFormat mjpegFormat{};
        mjpegFormat.formatIndex = 2;
        mjpegFormat.fcc = V4L2_PIX_FMT_MJPEG;

        ConfigFrame mjpeg360{};
        mjpeg360.index = 1;
        mjpeg360.width = 640;
        mjpeg360.height = 360;
        mjpeg360.intervals = {166666, 333333, 666666, 1000000, 5000000};
        mjpegFormat.frames.push_back(mjpeg360);

        ConfigFrame mjpeg720{};
        mjpeg720.index = 2;
        mjpeg720.width = 1280;
        mjpeg720.height = 720;
        mjpeg720.intervals = {166666, 333333, 666666, 1000000, 5000000};
        mjpegFormat.frames.push_back(mjpeg720);

        ConfigFrame mjpeg1080{};
        mjpeg1080.index = 3;
        mjpeg1080.width = 1920;
        mjpeg1080.height = 1080;
        mjpeg1080.intervals = {166666, 333333, 666666, 1000000, 5000000};
        mjpegFormat.frames.push_back(mjpeg1080);

        retVal.push_back(mjpegFormat);
    }
    return retVal;
}

std::shared_ptr<UVCProperties> UVCProvider::UVCDevice::parseUvcProperties() {
    std::shared_ptr<UVCProperties> ret = std::make_shared<UVCProperties>();
    ret->videoNode = mVideoNode;
    ret->streaming.formats = getFormats();
    ret->controlInterfaceNumber = CONTROL_INTERFACE_IDX;
    ret->streaming.interfaceNumber = STREAMING_INTERFACE_IDX;
    return ret;
}

UVCProvider::UVCDevice::UVCDevice(std::weak_ptr<UVCProvider> parent,
                                  const std::unordered_set<std::string>& ignoredNodes) {
    mParent = std::move(parent);

    // Initialize probe and commit controls with default values
    FormatTriplet defaultFormatTriplet(/*formatIndex*/ 1, /*frameSizeIndex*/ 1,
                                       /*frameInterval*/ 0);

    mVideoNode = getVideoNode(ignoredNodes);

    if (mVideoNode.empty()) {
        ALOGE("%s: mVideoNode is empty, what ?", __FUNCTION__);
        return;
    }

    if (openV4L2DeviceAndSubscribe(mVideoNode) != Status::OK) {
        ALOGE("%s: Unable to open and subscribe to V4l2 node %s ?", __FUNCTION__,
              mVideoNode.c_str());
        return;
    }
    setStreamingControl(&mCommit, &defaultFormatTriplet);
    setStreamingControl(&mProbe, &defaultFormatTriplet);
    mInited = true;
}

void UVCProvider::UVCDevice::closeUVCFd() {
    mINotifyFd.reset(); // No need to inotify_rm_watch as closing the fd frees up resources

    if (mUVCFd.get() >= 0) {
        struct v4l2_event_subscription subscription {};
        subscription.type = V4L2_EVENT_ALL;

        if (ioctl(mUVCFd.get(), VIDIOC_UNSUBSCRIBE_EVENT, &subscription) < 0) {
            ALOGE("%s Couldn't unsubscribe from V4L2 events error %s", __FUNCTION__,
                  strerror(errno));
        }
    }
    mUVCFd.reset();
}

UVCProvider::UVCDevice::~UVCDevice() {
    closeUVCFd();
}

std::string UVCProvider::getVideoNode(const std::unordered_set<std::string>& ignoredNodes) {
    std::string devNode;
    ALOGI("%s start scanning for existing V4L2 OUTPUT devices", __FUNCTION__);

    // When USB mode switches to UVC, ueventd creates /dev/video* asynchronously.
    // Retry for up to 3000ms (30 iterations * 100ms) to allow ueventd to create the node.
    for (int retry = 0; retry < 30; ++retry) {
        glob_t globRes;
        glob(kDeviceGlobPattern, /*flags*/ 0, /*error_callback*/ nullptr, &globRes);
        for (unsigned int i = 0; i < globRes.gl_pathc; ++i) {
            auto& node = globRes.gl_pathv[i];

            // Skip if the node should be ignored
            if (ignoredNodes.find(node) != ignoredNodes.end()) { continue; }

            if (isVideoOutputDevice(node)) {
                devNode = globRes.gl_pathv[i];
                ALOGI("%s found matching UVC video node: %s (attempt %d)", __FUNCTION__, devNode.c_str(), retry);
                break;
            }
        }
        globfree(&globRes);
        if (!devNode.empty()) {
            return devNode;
        }
        usleep(100000); // 100ms
    }

    ALOGE("%s failed to find any UVC VIDEO_OUTPUT device after retries", __FUNCTION__);
    return devNode;
}

bool UVCProvider::UVCDevice::isInited() const {
    return mInited;
}

void UVCProvider::UVCDevice::processSetupControlEvent(const struct usb_ctrlrequest* control,
                                                      struct uvc_request_data* resp) {
    uint8_t entityId = control->wIndex >> 8;
    uint8_t cs = control->wValue >> 8;
    uint8_t req = control->bRequest;

    ALOGI("%s: Control request bRequest=0x%02x entityId=%u cs=0x%02x wLength=%u",
          __FUNCTION__, req, entityId, cs, control->wLength);

    memset(resp->data, 0, sizeof(resp->data));

    // Entity 0: VideoControl Interface (e.g. Request Error Code Control)
    if (entityId == 0) {
        if (cs == 0x02 /* UVC_VC_REQUEST_ERROR_CODE_CONTROL */) {
            switch (req) {
                case UVC_GET_INFO:
                    resp->data[0] = 0x01; // GET supported
                    resp->length = 1;
                    return;
                case UVC_GET_CUR:
                case UVC_GET_DEF:
                    resp->data[0] = 0x00; // No error
                    resp->length = 1;
                    return;
                default:
                    break;
            }
        }
    } else if (entityId == 1) { // Entity 1: Camera Terminal (Input Terminal)
        if (cs == UVC_CT_AE_MODE_CONTROL) {
            switch (req) {
                case UVC_GET_INFO:
                    resp->data[0] = 0x03; // GET and SET supported
                    resp->length = 1;
                    return;
                case UVC_GET_DEF:
                    resp->data[0] = 0x02; // Auto mode default
                    resp->length = 1;
                    return;
                case UVC_GET_CUR:
                    resp->data[0] = mAutoExposureMode;
                    resp->length = 1;
                    return;
                case UVC_GET_MIN:
                    resp->data[0] = 0x01; // Manual mode
                    resp->length = 1;
                    return;
                case UVC_GET_MAX:
                    resp->data[0] = 0x02; // Auto mode
                    resp->length = 1;
                    return;
                case UVC_GET_RES:
                    resp->data[0] = 0x01;
                    resp->length = 1;
                    return;
                case UVC_SET_CUR:
                    mCurrentControlUnit = entityId;
                    mCurrentControlCS = cs;
                    resp->length = control->wLength > 0 ? control->wLength : 1;
                    return;
                default:
                    break;
            }
        }
    } else if (entityId == 2) { // Entity 2: Processing Unit
        if (cs == UVC_PU_POWER_LINE_FREQUENCY_CONTROL) {
            switch (req) {
                case UVC_GET_INFO:
                    resp->data[0] = 0x03; // GET and SET supported
                    resp->length = 1;
                    return;
                case UVC_GET_DEF:
                    resp->data[0] = 0x02; // 60 Hz default
                    resp->length = 1;
                    return;
                case UVC_GET_CUR:
                    resp->data[0] = mPowerLineFrequency;
                    resp->length = 1;
                    return;
                case UVC_GET_MIN:
                    resp->data[0] = 0x00; // Disabled
                    resp->length = 1;
                    return;
                case UVC_GET_MAX:
                    resp->data[0] = 0x02; // 60 Hz (or Auto)
                    resp->length = 1;
                    return;
                case UVC_GET_RES:
                    resp->data[0] = 0x01;
                    resp->length = 1;
                    return;
                case UVC_SET_CUR:
                    mCurrentControlUnit = entityId;
                    mCurrentControlCS = cs;
                    resp->length = control->wLength > 0 ? control->wLength : 1;
                    return;
                default:
                    break;
            }
        } else if (cs == UVC_PU_WHITE_BALANCE_TEMPERATURE_AUTO_CONTROL) {
            switch (req) {
                case UVC_GET_INFO:
                    resp->data[0] = 0x03; // GET and SET supported
                    resp->length = 1;
                    return;
                case UVC_GET_DEF:
                    resp->data[0] = 0x01; // Auto default
                    resp->length = 1;
                    return;
                case UVC_GET_CUR:
                    resp->data[0] = mAutoWhiteBalance;
                    resp->length = 1;
                    return;
                case UVC_GET_MIN:
                    resp->data[0] = 0x00;
                    resp->length = 1;
                    return;
                case UVC_GET_MAX:
                    resp->data[0] = 0x01;
                    resp->length = 1;
                    return;
                case UVC_GET_RES:
                    resp->data[0] = 0x01;
                    resp->length = 1;
                    return;
                case UVC_SET_CUR:
                    mCurrentControlUnit = entityId;
                    mCurrentControlCS = cs;
                    resp->length = control->wLength > 0 ? control->wLength : 1;
                    return;
                default:
                    break;
            }
        } else if (cs == 0x0a /* UVC_PU_WHITE_BALANCE_TEMPERATURE_CONTROL */) {
            switch (req) {
                case UVC_GET_INFO:
                    resp->data[0] = 0x03; // GET and SET supported
                    resp->length = 1;
                    return;
                case UVC_GET_DEF:
                case UVC_GET_CUR: {
                    uint16_t val = mWhiteBalanceTemperature;
                    resp->data[0] = val & 0xFF;
                    resp->data[1] = (val >> 8) & 0xFF;
                    resp->length = 2;
                    return;
                }
                case UVC_GET_MIN:
                    resp->data[0] = 0xF0; // 2800 K (0x0AF0)
                    resp->data[1] = 0x0A;
                    resp->length = 2;
                    return;
                case UVC_GET_MAX:
                    resp->data[0] = 0x64; // 6500 K (0x1964)
                    resp->data[1] = 0x19;
                    resp->length = 2;
                    return;
                case UVC_GET_RES:
                    resp->data[0] = 0x0A; // 10 K (0x000A)
                    resp->data[1] = 0x00;
                    resp->length = 2;
                    return;
                case UVC_SET_CUR:
                    mCurrentControlUnit = entityId;
                    mCurrentControlCS = cs;
                    resp->length = control->wLength > 0 ? control->wLength : 2;
                    return;
                default:
                    break;
            }
        } else if (cs == UVC_PU_DIGITAL_MULTIPLIER_CONTROL) {
            switch (req) {
                case UVC_GET_INFO:
                    resp->data[0] = 0x03;
                    resp->length = 1;
                    return;
                case UVC_GET_DEF:
                case UVC_GET_CUR:
                case UVC_GET_MIN:
                case UVC_GET_MAX:
                    resp->data[0] = 0x00;
                    resp->data[1] = 0x00;
                    resp->length = 2;
                    return;
                case UVC_GET_RES:
                    resp->data[0] = 0x01;
                    resp->data[1] = 0x00;
                    resp->length = 2;
                    return;
                case UVC_SET_CUR:
                    mCurrentControlUnit = entityId;
                    mCurrentControlCS = cs;
                    resp->length = control->wLength > 0 ? control->wLength : 2;
                    return;
                default:
                    break;
            }
        }
    }

    // Unhandled controls: stall EP0 so host knows they are unsupported
    ALOGW("%s: Unsupported Control request entityId=%u cs=0x%02x req=0x%02x - stalling ep0",
          __FUNCTION__, entityId, cs, req);
    resp->length = -EL2HLT;
}

void UVCProvider::UVCDevice::processSetupStreamingEvent(const struct usb_ctrlrequest* request,
                                                        struct uvc_request_data* response) {
    uint8_t requestType = request->bRequest;
    uint8_t controlSelect = request->wValue >> 8;
    if (controlSelect != UVC_VS_PROBE_CONTROL && controlSelect != UVC_VS_COMMIT_CONTROL) {
        ALOGE("%s: control select %u is invalid", __FUNCTION__, controlSelect);
        memset(response->data, 0, sizeof(response->data));
        response->length = -EL2HLT;
        return;
    }

    struct uvc_streaming_control* ctrl =
            reinterpret_cast<struct uvc_streaming_control*>(response->data);
    memset(response->data, 0, sizeof(response->data));
    // Always use UVC 1.5 size (48 bytes) as default - hosts expect this
    response->length = request->wLength > 0 ? request->wLength : UVC_STREAMING_CONTROL_SIZE_V15;
    FormatTriplet maxFormatTriplet(/*formatIndex*/ UINT8_MAX,
                                   /*frameSizeIndex*/ UINT8_MAX,
                                   /*frameInterval*/ UINT32_MAX);
    FormatTriplet defaultFormatTriplet(/*formatIndex*/ 1, /*frameSizeIndex*/ 1,
                                       /*frameInterval*/ 0);

    switch (requestType) {
        case UVC_SET_CUR:
            mCurrentControlState = controlSelect;
            // UVC 1.5 spec section 4.3.1
            response->length = request->wLength > 0 ? request->wLength : 48;
            break;
        case UVC_GET_CUR:
            // Copy the 34-byte struct, remaining bytes are already zeroed by memset above
            if (controlSelect == UVC_VS_PROBE_CONTROL) {
                memcpy(ctrl, &mProbe, sizeof(struct uvc_streaming_control));
            } else {
                memcpy(ctrl, &mCommit, sizeof(struct uvc_streaming_control));
            }
            response->length = request->wLength > 0 ? std::min((uint16_t)request->wLength, (uint16_t)UVC_STREAMING_CONTROL_SIZE_V15) : UVC_STREAMING_CONTROL_SIZE_V15;
            ALOGI("%s: GET_CUR %s response length=%d fmtIdx=%u frmIdx=%u interval=%u",
                  __FUNCTION__,
                  controlSelect == UVC_VS_PROBE_CONTROL ? "PROBE" : "COMMIT",
                  response->length, ctrl->bFormatIndex, ctrl->bFrameIndex,
                  ctrl->dwFrameInterval);
            break;
        case UVC_GET_MAX:
            setStreamingControl(ctrl, &maxFormatTriplet);
            response->length = request->wLength > 0 ? std::min((uint16_t)request->wLength, (uint16_t)UVC_STREAMING_CONTROL_SIZE_V15) : UVC_STREAMING_CONTROL_SIZE_V15;
            break;
        case UVC_GET_MIN:
        case UVC_GET_DEF:
            setStreamingControl(ctrl, &defaultFormatTriplet);
            response->length = request->wLength > 0 ? std::min((uint16_t)request->wLength, (uint16_t)UVC_STREAMING_CONTROL_SIZE_V15) : UVC_STREAMING_CONTROL_SIZE_V15;
            break;
        case UVC_GET_RES:
            memset(ctrl, 0, UVC_STREAMING_CONTROL_SIZE_V15);
            response->length = request->wLength > 0 ? std::min((uint16_t)request->wLength, (uint16_t)UVC_STREAMING_CONTROL_SIZE_V15) : UVC_STREAMING_CONTROL_SIZE_V15;
            break;
        case UVC_GET_LEN:
            // UVC 1.5 spec section 4.3.1
            response->data[0] = 0x30;
            response->data[1] = 0x00;
            response->length = 2;
            break;
        case UVC_GET_INFO:
            // UVC 1.5 Spec Section 4.1.2 "Get Request"
            response->data[0] = 0x3;
            response->length = 1;
            break;
        default:
            ALOGE("%s requestType %u not supported", __FUNCTION__, requestType);
            response->length = -EL2HLT;
            break;
    }
}

void UVCProvider::UVCDevice::processSetupClassEvent(const struct usb_ctrlrequest* request,
                                                    struct uvc_request_data* response) {
    uint8_t interface = request->wIndex & 0xff;
    ALOGV("%s: Interface %u", __FUNCTION__, interface);

    if ((request->bRequestType & USB_RECIP_MASK) != USB_RECIP_INTERFACE) {
        ALOGE("Invalid bRequestType byte %u", request->bRequestType);
        response->length = -EL2HLT;
        return;
    }

    if (interface == mUVCProperties->controlInterfaceNumber) {
        processSetupControlEvent(request, response);
    } else if (interface == mUVCProperties->streaming.interfaceNumber) {
        processSetupStreamingEvent(request, response);
    } else {
        ALOGW("%s: Unknown interface %u", __FUNCTION__, interface);
        response->length = -EL2HLT;
    }
}

void UVCProvider::UVCDevice::processSetupEvent(const struct usb_ctrlrequest* request,
                                               struct uvc_request_data* response) {
    uint8_t type = request->bRequestType;
    uint8_t requestCode = request->bRequest;
    uint16_t length = request->wLength;
    uint16_t index = request->wIndex;
    uint16_t value = request->wValue;
    ALOGV("%s: type %u requestCode %u length %u index %u value %u", __FUNCTION__, type, requestCode,
          length, index, value);
    switch (type & USB_TYPE_MASK) {
        case USB_TYPE_STANDARD:
            ALOGW("USB_TYPE_STANDARD request not being handled");
            response->length = -EL2HLT;
            break;
        case USB_TYPE_CLASS:
            processSetupClassEvent(request, response);
            break;
        default:
            ALOGE("%s: Unknown request type %u", __FUNCTION__, type);
            response->length = -EL2HLT;
            break;
    }
}

void UVCProvider::UVCDevice::setStreamingControl(struct uvc_streaming_control* streamingControl,
                                                 const FormatTriplet* req) {
    if (mUVCProperties == nullptr || mUVCProperties->streaming.formats.empty()) {
        ALOGE("%s: mUVCProperties or formats is empty!", __FUNCTION__);
        return;
    }
    // frame and format index start from 1.
    uint8_t chosenFormatIndex = req->formatIndex > mUVCProperties->streaming.formats.size()
                                        ? mUVCProperties->streaming.formats.size()
                                        : req->formatIndex;
    if (chosenFormatIndex <= 0) {
        chosenFormatIndex = 1;
    }
    const ConfigFormat& chosenFormat = mUVCProperties->streaming.formats[chosenFormatIndex - 1];
    if (chosenFormat.frames.empty()) {
        ALOGE("%s: chosenFormat.frames is empty!", __FUNCTION__);
        return;
    }
    uint8_t chosenFrameIndex = req->frameSizeIndex > chosenFormat.frames.size()
                                       ? chosenFormat.frames.size()
                                       : req->frameSizeIndex;
    if (chosenFrameIndex <= 0) {
        chosenFrameIndex = 1;
    }
    ALOGV("%s: chosenFormatIndex %d chosenFrameIndex: %d", __FUNCTION__, chosenFormatIndex,
            chosenFrameIndex);
    const ConfigFrame& chosenFrame = chosenFormat.frames[chosenFrameIndex - 1];
    uint32_t reqFrameInterval = req->frameInterval;
    bool largerFound = false;
    // Choose the first frame interval >= requested. Frame intervals are expected to be in
    // ascending order.
    for (auto frameInterval : chosenFrame.intervals) {
        if (reqFrameInterval <= frameInterval) {
            reqFrameInterval = frameInterval;
            largerFound = true;
            break;
        }
    }
    if (!largerFound && !chosenFrame.intervals.empty()) {
        reqFrameInterval = chosenFrame.intervals[chosenFrame.intervals.size() - 1];
    }
    memset(streamingControl, 0, sizeof(*streamingControl));

    // TODO((b/267794640): Add documentation for magic numbers used here and elsewhere.
    streamingControl->bmHint = 1;
    streamingControl->bmFramingInfo = 3;
    streamingControl->bPreferedVersion = 1;
    streamingControl->bMaxVersion = 1;

    streamingControl->bFormatIndex = chosenFormatIndex;
    streamingControl->bFrameIndex = chosenFrameIndex;
    streamingControl->dwFrameInterval = reqFrameInterval;
    streamingControl->dwMaxPayloadTransferSize = GetUintProperty(kUsbPayloadTransferSizeProperty,
                                                                 USB_PAYLOAD_TRANSFER_SIZE);
    switch (streamingControl->dwMaxPayloadTransferSize) {
        case 1024:
        case 2048:
        case 3072:
            break;
        default:
            ALOGE("%s Invalid dwMaxPayloadTransferSize from property: %d",
                  __FUNCTION__, streamingControl->dwMaxPayloadTransferSize);
            streamingControl->dwMaxPayloadTransferSize = USB_PAYLOAD_TRANSFER_SIZE;
            break;
    }
    switch (chosenFormat.fcc) {
        case V4L2_PIX_FMT_YUYV:
        case V4L2_PIX_FMT_MJPEG:
            streamingControl->dwMaxVideoFrameSize = chosenFrame.width * chosenFrame.height * 2;
            break;
        default:
            ALOGE("%s Video format is not YUYV or MJPEG ??", __FUNCTION__);
    }
}

void UVCProvider::UVCDevice::commitControls() {
    if (mUVCProperties == nullptr || mUVCProperties->streaming.formats.empty()) {
        ALOGE("%s: formats is empty!", __FUNCTION__);
        return;
    }
    uint8_t fmtIdx = mCommit.bFormatIndex > 0 && mCommit.bFormatIndex <= mUVCProperties->streaming.formats.size()
                             ? mCommit.bFormatIndex - 1 : 0;
    const ConfigFormat& commitFormat = mUVCProperties->streaming.formats[fmtIdx];
    if (commitFormat.frames.empty()) {
        ALOGE("%s: commitFormat.frames is empty!", __FUNCTION__);
        return;
    }
    uint8_t frmIdx = mCommit.bFrameIndex > 0 && mCommit.bFrameIndex <= commitFormat.frames.size()
                             ? mCommit.bFrameIndex - 1 : 0;
    const ConfigFrame& commitFrame = commitFormat.frames[frmIdx];
    mFps = FRAME_INTERVAL_NUM / mCommit.dwFrameInterval;

    memset(&mV4l2Format, 0, sizeof(mV4l2Format));
    mV4l2Format.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    mV4l2Format.fmt.pix.width = commitFrame.width;
    mV4l2Format.fmt.pix.height = commitFrame.height;
    mV4l2Format.fmt.pix.pixelformat = commitFormat.fcc;
    mV4l2Format.fmt.pix.field = V4L2_FIELD_ANY;
    mV4l2Format.fmt.pix.sizeimage = mCommit.dwMaxVideoFrameSize;

    // Call ioctl VIDIOC_S_FMT which may change the fields in mV4l2Format
    if (ioctl(mUVCFd.get(), VIDIOC_S_FMT, &mV4l2Format) < 0) {
        ALOGE("%s Unable to set pixel format with the uvc gadget driver: %s", __FUNCTION__,
              strerror(errno));
        return;
    }

    v4l2_streamparm streamparm{};
    // The gadget requires streamparam.type to be set for VIDIOC_G_PARM as well
    streamparm.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    if (ioctl(mUVCFd.get(), VIDIOC_G_PARM, &streamparm) < 0) {
        if (errno == ENOTTY) {
            ALOGV("%s VIDIOC_G_PARM unsupported on device", __FUNCTION__);
        } else {
            ALOGE("%s Unable to get default stream parameters with the uvc gadget driver: %s",
                  __FUNCTION__, strerror(errno));
            return;
        }
    }

    streamparm.parm.output.timeperframe.numerator = mCommit.dwFrameInterval;
    streamparm.parm.output.timeperframe.denominator = FRAME_INTERVAL_NUM;
    if (ioctl(mUVCFd.get(), VIDIOC_S_PARM, &streamparm) < 0) {
        if (errno == ENOTTY) {
            ALOGV("%s VIDIOC_S_PARM unsupported on device", __FUNCTION__);
        } else {
            ALOGE("%s Unable to set stream parameters with the uvc gadget driver: %s", __FUNCTION__,
                  strerror(errno));
            return;
        }
    }

    ALOGI("%s controls committed frame width %u, height %u, format %u, sizeimage %u"
          " frame rate %u mjpeg fourcc %u",
          __FUNCTION__, mV4l2Format.fmt.pix.width, mV4l2Format.fmt.pix.height,
          mV4l2Format.fmt.pix.pixelformat, mV4l2Format.fmt.pix.sizeimage, mFps, V4L2_PIX_FMT_MJPEG);
}

void UVCProvider::UVCDevice::processDataEvent(const struct uvc_request_data* data) {
    if (mCurrentControlCS != 0) {
        ALOGI("%s: Control DATA event unit=%u cs=0x%02x length=%d data[0]=%u",
              __FUNCTION__, mCurrentControlUnit, mCurrentControlCS, data->length, data->data[0]);
        if (mCurrentControlCS == UVC_PU_POWER_LINE_FREQUENCY_CONTROL) {
            mPowerLineFrequency = data->data[0];
        } else if (mCurrentControlCS == UVC_PU_WHITE_BALANCE_TEMPERATURE_AUTO_CONTROL) {
            mAutoWhiteBalance = data->data[0];
        } else if (mCurrentControlCS == 0x0a /* UVC_PU_WHITE_BALANCE_TEMPERATURE_CONTROL */ && data->length >= 2) {
            mWhiteBalanceTemperature = data->data[0] | (data->data[1] << 8);
            ALOGI("%s: SET_CUR White Balance Temperature = %u K", __FUNCTION__, mWhiteBalanceTemperature);
        } else if (mCurrentControlCS == UVC_CT_AE_MODE_CONTROL) {
            mAutoExposureMode = data->data[0];
        }
        mCurrentControlCS = 0;
        mCurrentControlUnit = 0;
        return;
    }

    const struct uvc_streaming_control* controlReq =
            reinterpret_cast<const struct uvc_streaming_control*>(&data->data);

    ALOGI("%s: data->length=%d controlState=%u fmtIdx=%u frmIdx=%u interval=%u",
          __FUNCTION__, data->length, mCurrentControlState,
          controlReq->bFormatIndex, controlReq->bFrameIndex,
          controlReq->dwFrameInterval);

    FormatTriplet triplet(controlReq->bFormatIndex, controlReq->bFrameIndex,
                          controlReq->dwFrameInterval);

    switch (mCurrentControlState) {
        case UVC_VS_PROBE_CONTROL:
            setStreamingControl(&mProbe, &triplet);
            ALOGI("%s: PROBE set: fmtIdx=%u frmIdx=%u interval=%u maxFrame=%u maxPayload=%u",
                  __FUNCTION__, mProbe.bFormatIndex, mProbe.bFrameIndex,
                  mProbe.dwFrameInterval, mProbe.dwMaxVideoFrameSize,
                  mProbe.dwMaxPayloadTransferSize);
            break;
        case UVC_VS_COMMIT_CONTROL:
            setStreamingControl(&mCommit, &triplet);
            ALOGI("%s: COMMIT set: fmtIdx=%u frmIdx=%u interval=%u maxFrame=%u maxPayload=%u",
                  __FUNCTION__, mCommit.bFormatIndex, mCommit.bFrameIndex,
                  mCommit.dwFrameInterval, mCommit.dwMaxVideoFrameSize,
                  mCommit.dwMaxPayloadTransferSize);
            commitControls();
            break;
        default:
            ALOGE("mCurrentControlState is UNDEFINED");
            break;
    }
}

std::shared_ptr<Buffer> UVCProvider::UVCDevice::mapBuffer(uint32_t i) {
    struct v4l2_buffer buffer {};

    buffer.index = i;
    buffer.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    buffer.memory = V4L2_MEMORY_MMAP;

    if (ioctl(mUVCFd.get(), VIDIOC_QUERYBUF, &buffer) < 0) {
        ALOGE("%s: Unable to query V4L2 buffer index %u from gadget driver: %s", __FUNCTION__, i,
              strerror(errno));
        return nullptr;
    }

    void* mem = mmap(/*addr*/ nullptr, buffer.length, PROT_READ | PROT_WRITE, MAP_SHARED,
                     mUVCFd.get(), buffer.m.offset);
    if (mem == MAP_FAILED) {
        ALOGE("%s: Unable to map V4L2 buffer index %u from gadget driver: %s", __FUNCTION__, i,
              strerror(errno));
        return nullptr;
    }
    ALOGV("%s: Allocated and mapped buffer at %p of size %u", __FUNCTION__, mem, buffer.length);
    return std::make_shared<V4L2Buffer>(mem, &buffer);
}

Status UVCProvider::UVCDevice::allocateAndMapBuffers(
        std::shared_ptr<Buffer>* consumerBuffer,
        std::vector<std::shared_ptr<Buffer>>* producerBuffers) {
    if (consumerBuffer == nullptr || producerBuffers == nullptr) {
        ALOGE("%s: ConsumerBuffer / producerBuffers are null", __FUNCTION__);
        return Status::ERROR;
    }
    *consumerBuffer = nullptr;
    producerBuffers->clear();
    struct v4l2_requestbuffers requestBuffers {};

    requestBuffers.count = NUM_BUFFERS_ALLOC;
    requestBuffers.memory = V4L2_MEMORY_MMAP;
    requestBuffers.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;

    // Request the driver to allocate buffers
    if (ioctl(mUVCFd.get(), VIDIOC_REQBUFS, &requestBuffers) < 0) {
        ALOGE("%s: Unable to request V4L2 buffers from gadget driver: %s", __FUNCTION__,
              strerror(errno));
        return Status::ERROR;
    }

    if (requestBuffers.count != NUM_BUFFERS_ALLOC) {
        ALOGE("%s: Gadget driver could only allocate %u buffers instead of %u", __FUNCTION__,
              requestBuffers.count, NUM_BUFFERS_ALLOC);
        // TODO: We should probably be freeing buffers here
        return Status::ERROR;
    }

    // First buffer is consumer buffer
    *consumerBuffer = mapBuffer(0);
    if (*consumerBuffer == nullptr) {
        ALOGE("%s: Mapping consumer buffer failed", __FUNCTION__);
        return Status::ERROR;
    }

    // The rest are producer buffers
    for (uint32_t i = 1; i < NUM_BUFFERS_ALLOC; i++) {
        std::shared_ptr<Buffer> buffer = mapBuffer(i);
        if (buffer == nullptr) {
            ALOGE("%s: Mapping producer buffer index %u failed", __FUNCTION__, i);
            *consumerBuffer = nullptr;
            producerBuffers->clear();
            return Status::ERROR;
        }
        producerBuffers->push_back(buffer);
    }
    return Status::OK;
}

Status UVCProvider::UVCDevice::unmapBuffer(std::shared_ptr<Buffer>& buffer) {
    if (buffer->getMem() != nullptr) {
        if (munmap(buffer->getMem(), buffer->getLength()) < 0) {
            ALOGE("%s: munmap failed for buffer with pointer %p", __FUNCTION__, buffer->getMem());
            return Status::ERROR;
        }
    }
    return Status::OK;
}

void UVCProvider::UVCDevice::destroyBuffers(std::shared_ptr<Buffer>& consumerBuffer,
                                            std::vector<std::shared_ptr<Buffer>>& producerBuffers) {
    if (unmapBuffer(consumerBuffer) != Status::OK) {
        ALOGE("%s: Failed to unmap consumer buffer, continuing producer buffer cleanup anyway",
              __FUNCTION__);
    }
    for (auto& buf : producerBuffers) {
        if (unmapBuffer(buf) != Status::OK) {
            ALOGE("%s: Failed to unmap producer buffer, continuing buffer cleanup anyway",
                  __FUNCTION__);
        }
    }
    struct v4l2_requestbuffers zeroRequest {};
    zeroRequest.count = 0;
    zeroRequest.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    zeroRequest.memory = V4L2_MEMORY_MMAP;

    if (ioctl(mUVCFd.get(), VIDIOC_REQBUFS, &zeroRequest) < 0) {
        ALOGE("%s: request to free buffers from uvc gadget driver failed %s", __FUNCTION__,
              strerror(errno));
    }
}

Status UVCProvider::UVCDevice::getFrameAndQueueBufferToGadgetDriver(bool firstBuffer) {
    if (!mIsStreaming.load() || mBufferManager == nullptr) {
        return Status::ERROR;
    }

    // Intercept any pending STREAMOFF / DISCONNECT before proceeding
    struct v4l2_event pendingEvt {};
    while (ioctl(mUVCFd.get(), VIDIOC_DQEVENT, &pendingEvt) == 0) {
        ALOGI("%s: intercepted event %u during getFrameAndQueueBufferToGadgetDriver", __FUNCTION__, pendingEvt.type);
        if (pendingEvt.type == UVC_EVENT_STREAMOFF || pendingEvt.type == UVC_EVENT_DISCONNECT) {
            processStreamOffEvent();
            return Status::ERROR;
        }
    }

    // If first buffer, also call the STREAMON ioctl on uvc device
    ALOGV("%s: E", __FUNCTION__);
    if (firstBuffer) {
        int type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        if (ioctl(mUVCFd.get(), VIDIOC_STREAMON, &type) < 0) {
            ALOGE("%s: VIDIOC_STREAMON failed %s", __FUNCTION__, strerror(errno));
            return Status::ERROR;
        }
    }
    Buffer* buffer = mBufferManager->getFilledBufferAndSwap(firstBuffer ? 2000 : 200);
    if (!mIsStreaming.load() || buffer == nullptr) {
        ALOGE("%s: getFilledBufferAndSwap returned null (firstBuffer=%d, isStreaming=%d)",
              __FUNCTION__, firstBuffer, mIsStreaming.load());
        return Status::ERROR;
    }

    // Intercept again after wait in case host stopped while waiting for camera buffer!
    while (ioctl(mUVCFd.get(), VIDIOC_DQEVENT, &pendingEvt) == 0) {
        ALOGI("%s: intercepted event %u after getFilledBufferAndSwap", __FUNCTION__, pendingEvt.type);
        if (pendingEvt.type == UVC_EVENT_STREAMOFF || pendingEvt.type == UVC_EVENT_DISCONNECT) {
            processStreamOffEvent();
            return Status::ERROR;
        }
    }

    if (!mIsStreaming.load()) {
        ALOGI("%s: streaming stopped before VIDIOC_QBUF, aborting queue", __FUNCTION__);
        return Status::ERROR;
    }

    struct v4l2_buffer v4L2Buffer = *(static_cast<V4L2Buffer*>(buffer)->getV4L2Buffer());
    ALOGV("%s: got buffer, queueing it with index %u", __FUNCTION__, v4L2Buffer.index);

    if (ioctl(mUVCFd.get(), VIDIOC_QBUF, &v4L2Buffer) < 0) {
        ALOGE("%s: VIDIOC_QBUF failed on gadget driver: %s", __FUNCTION__, strerror(errno));
        return Status::ERROR;
    }
    ALOGV("%s: X", __FUNCTION__);
    return Status::OK;
}

void UVCProvider::UVCDevice::processStreamOffEvent() {
    bool wasStreaming = mIsStreaming.exchange(false);
    if (mBufferManager != nullptr) {
        mBufferManager->stop();
    }
    if (wasStreaming) {
        int type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        if (ioctl(mUVCFd.get(), VIDIOC_STREAMOFF, &type) < 0) {
            ALOGE("%s: uvc gadget driver request to switch stream off failed %s", __FUNCTION__,
                  strerror(errno));
        }
        DeviceAsWebcamServiceManager::kInstance->stopStreaming();
    }

    mFrameProvider.reset();
    mBufferManager.reset();
    memset(&mCommit, 0, sizeof(mCommit));
    memset(&mProbe, 0, sizeof(mProbe));
    FormatTriplet defaultFormatTriplet(/*formatIndex*/ 1, /*frameSizeIndex*/ 1,
                                       /*frameInterval*/ 0);
    setStreamingControl(&mCommit, &defaultFormatTriplet);
    setStreamingControl(&mProbe, &defaultFormatTriplet);
    memset(&mV4l2Format, 0, sizeof(mV4l2Format));
    mFps = 0;
}

void UVCProvider::UVCDevice::processStreamOnEvent() {
    // Allocate V4L2 and map buffers for circulation between camera and UVCDevice
    mBufferManager = std::make_shared<BufferManager>(this);
    CameraConfig config;
    config.width = mV4l2Format.fmt.pix.width;
    config.height = mV4l2Format.fmt.pix.height;
    config.fcc = mV4l2Format.fmt.pix.pixelformat;
    config.fps = mFps;

    mFrameProvider = std::make_shared<SdkFrameProvider>(mBufferManager, config);
    mFrameProvider->setStreamConfig();
    mFrameProvider->startStreaming();

    mIsStreaming.store(true);
    // Queue first buffer to start the stream
    if (getFrameAndQueueBufferToGadgetDriver(true) != Status::OK) {
        ALOGE("%s: Queueing first buffer to gadget driver failed, stream not started",
              __FUNCTION__);
        mIsStreaming.store(false);
        return;
    }
    auto parent = mParent.lock();
    parent->watchStreamEvent();
}

UVCProvider::~UVCProvider() {
    if (mUVCListenerThread.joinable()) {
        mListenToUVCFds = false;
        mUVCListenerThread.join();
    }

    if (mUVCDevice) {
        if (mUVCDevice->getUVCFd() >= 0) {
            mEpollW.remove(mUVCDevice->getUVCFd());
        }
        if (mUVCDevice->getINotifyFd() >= 0) {
            mEpollW.remove(mUVCDevice->getINotifyFd());
        }
    }
    mUVCDevice = nullptr;
}

Status UVCProvider::init() {
    // TODO: What in the world?
    return mEpollW.init();
}

void UVCProvider::UVCDevice::processStreamEvent() {
    if (!mIsStreaming.load() || mBufferManager == nullptr) {
        return;
    }
    // Dequeue producer buffer
    struct v4l2_buffer v4L2Buffer {};
    v4L2Buffer.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    v4L2Buffer.memory = V4L2_MEMORY_MMAP;

    if (ioctl(mUVCFd.get(), VIDIOC_DQBUF, &v4L2Buffer) < 0) {
        if (errno == EAGAIN || errno == EINTR) {
            return;
        }
        ALOGE("%s: VIDIOC_DQBUF failed %s", __FUNCTION__, strerror(errno));
        return;
    }
    if (!mIsStreaming.load() || mBufferManager == nullptr) {
        return;
    }
    // Get camera frame and queue it to gadget driver
    if (getFrameAndQueueBufferToGadgetDriver() != Status::OK) {
        return;
    }
}
Status UVCProvider::UVCDevice::encodeImage(AHardwareBuffer* buffer, long timestamp, int rotation) {
    if (!mIsStreaming.load() || mFrameProvider == nullptr) {
        ALOGV("%s: encodeImage called but stream is not active", __FUNCTION__);
        return Status::ERROR;
    }
    return mFrameProvider->encodeImage(buffer, timestamp, rotation);
}

void UVCProvider::processUVCEvent() {
    if (mUVCDevice == nullptr) {
        return;
    }
    int deviceFd = mUVCDevice->getUVCFd();
    if (deviceFd < 0) {
        return;
    }

    struct v4l2_event event {};
    while (ioctl(deviceFd, VIDIOC_DQEVENT, &event) == 0) {
        struct uvc_event* uvcEvent = reinterpret_cast<struct uvc_event*>(&event.u.data);
        struct uvc_request_data uvcResponse {};
        switch (event.type) {
            case UVC_EVENT_CONNECT:
                break;
            case UVC_EVENT_DISCONNECT:
                ALOGI("%s Disconnect event", __FUNCTION__);
                stopService();
                return;
            case UVC_EVENT_SETUP:
                ALOGV(" %s: Setup event ", __FUNCTION__);
                if (mUVCDevice != nullptr) {
                    mUVCDevice->processSetupEvent(&(uvcEvent->req), &uvcResponse);
                }
                if (ioctl(deviceFd, UVCIOC_SEND_RESPONSE, &uvcResponse) < 0) {
                    ALOGE("%s Unable to send response to uvc gadget driver %s", __FUNCTION__, strerror(errno));
                }
                break;
            case UVC_EVENT_DATA:
                ALOGV(" %s: Data event", __FUNCTION__);
                if (mUVCDevice != nullptr) {
                    mUVCDevice->processDataEvent(&(uvcEvent->data));
                }
                break;
            case UVC_EVENT_STREAMON:
                ALOGI("%s STREAMON event", __FUNCTION__);
                if (mUVCDevice != nullptr) {
                    mUVCDevice->processStreamOnEvent();
                }
                break;
            case UVC_EVENT_STREAMOFF:
                ALOGI("%s STREAMOFF event", __FUNCTION__);
                if (mUVCDevice != nullptr) {
                    mUVCDevice->processStreamOffEvent();
                    mEpollW.modify(mUVCDevice->getUVCFd(), EPOLLPRI);
                }
                break;
            default:
                ALOGI(" UVC Event unsupported %u", event.type);
                break;
        }
    }
    if (errno != EAGAIN && errno != EINTR) {
        ALOGE("%s Failed to dequeue V4L2 event : %s", __FUNCTION__, strerror(errno));
    }
}

// TODO: seems unnecessary
void UVCProvider::watchStreamEvent() {
    mEpollW.modify(mUVCDevice->getUVCFd(), EPOLLPRI | EPOLLOUT);
}

void UVCProvider::ListenToUVCFds() {
    // For UVC events
    ALOGI("%s Start to listen to device fd %d and inotify_fd %d", __FUNCTION__,
          mUVCDevice->getUVCFd(), mUVCDevice->getINotifyFd());

    // Listen to inotify events for node removal
    mEpollW.add(mUVCDevice->getINotifyFd(), EPOLLIN);
    // Listen to V4L2 events
    mEpollW.add(mUVCDevice->getUVCFd(), EPOLLPRI);
    // For stream events : dequeue and queue buffers
    while (mListenToUVCFds) {
        Events events = mEpollW.waitForEvents();
        for (auto event : events) {
            if (!mListenToUVCFds || mUVCDevice == nullptr) {
                break;
            }
            if (mUVCDevice->getINotifyFd() == event.data.fd && (event.events & EPOLLIN)) {
                // File system event on the V4L2 node
                if (processINotifyEvent()) {
                    break; // Stop handling current events if the service was stopped.
                }
            } else {
                // V4L2 event
                // Priority event might come with regular events, so one event could have both
                if (event.events & EPOLLPRI) {
                    processUVCEvent();
                }

                if (!mListenToUVCFds || mUVCDevice == nullptr) {
                    break;
                }

                if (event.events & EPOLLOUT) {
                    if (mUVCDevice->isStreaming()) {
                        mUVCDevice->processStreamEvent();
                    } else {
                        ALOGW("mUVCDevice is null or not streaming, ignoring EPOLLOUT");
                    }
                } else if (!(event.events & EPOLLPRI)) {
                    ALOGW("Which event fd is %d ? event %u", event.data.fd, event.events);
                }
            }
        }
    }
}

bool UVCProvider::processINotifyEvent() {
    // minimum size to read one event fully
    ALOGV("%s: Processing inotify event", __FUNCTION__);
    constexpr size_t BUF_SIZE = sizeof(struct inotify_event) + NAME_MAX + 1;
    char buf[BUF_SIZE];
    int len = 0;
    while ((len = read(mUVCDevice->getINotifyFd(), buf, BUF_SIZE)) >= 0) {
        for (int i = 0; i < len;) {
            struct inotify_event* event = reinterpret_cast<inotify_event*>(&buf[i]);
            i += sizeof(struct inotify_event) + event->len;

            ALOGV("%s: Read inotify_event: wd(%d); mask(%u); cookie(%u); len(%u); name(%s)",
                  __FUNCTION__, event->wd, event->mask, event->cookie, event->cookie,
                  &event->name[0]);

            // Make sure the V4L2 node is actually removed before stopping service.
            if ((event->mask & IN_ATTRIB) && access(mUVCDevice->getCurrentVideoNode(), F_OK)) {
                // V4L2 node unlinked. Stop service as "UVC_EVENT_DISCONNECT" won't be coming in
                // anymore.
                ALOGW("%s: V4L2 node removed without UVC_EVENT_DISCONNECT. Stopping Service.",
                      __FUNCTION__);
                stopService();
                return true;
            }
        }
    }
    ALOGV("%s: Could not read from inotify_fd(%d). Error(%d): %s", __FUNCTION__,
          mUVCDevice->getINotifyFd(), errno, strerror(errno));
    return false;
}

int UVCProvider::encodeImage(AHardwareBuffer* buffer, long timestamp, int rotation) {
    if (mUVCDevice == nullptr || !mUVCDevice->isStreaming()) {
        return -1;
    }
    return mUVCDevice->encodeImage(buffer, timestamp, rotation) == Status::OK ? 0 : -1;
}

void UVCProvider::startUVCListenerThread() {
    mListenToUVCFds = true;
    mUVCListenerThread =
            DeviceAsWebcamNative::createJniAttachedThread(&UVCProvider::ListenToUVCFds, this);
    ALOGI("Started new UVCListenerThread");
}

void UVCProvider::stopAndWaitForUVCListenerThread() {
    // This thread stays alive till onDestroy is called.
    if (mUVCListenerThread.joinable()) {
        mListenToUVCFds = false;
        mUVCListenerThread.join();
    }
}

Status UVCProvider::startService(const std::unordered_set<std::string>& ignoredNodes) {
    // Resets old state for epoll since this is a new start for the service.
    mEpollW.init();
    if (mUVCDevice != nullptr) {
        mUVCDevice->closeUVCFd();
    }
    mUVCDevice = std::make_shared<UVCDevice>(shared_from_this(), ignoredNodes);
    if (!mUVCDevice->isInited()) {
        return Status::ERROR;
    }
    stopAndWaitForUVCListenerThread();  // Just in case it is already running
    startUVCListenerThread();
    return Status::OK;
}

void UVCProvider::stopService() {
    mListenToUVCFds = false;
    if (mUVCDevice != nullptr) {
        mUVCDevice->processStreamOffEvent();
        if (mUVCDevice->getUVCFd() >= 0) {
            mEpollW.remove(mUVCDevice->getUVCFd());
        }
        if (mUVCDevice->getINotifyFd() >= 0) {
            mEpollW.remove(mUVCDevice->getINotifyFd());
        }
        mUVCDevice->closeUVCFd();
        mUVCDevice = nullptr;
    }
    // Signal the service to stop.
    // UVC Provider will get destructed when the Java Service is destroyed.
    DeviceAsWebcamServiceManager::kInstance->stopService();
}

}  // namespace webcam
}  // namespace android
