/*
 * Copyright (C) 2024-2025 The LineageOS Project
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <thread>

#include "Legacy2Aidl.h"
#include "Session.h"

#include "CancellationSignal.h"

namespace aidl::android::hardware::biometrics::fingerprint {

namespace {
struct DeathCookie {
    std::weak_ptr<Session> session;
};

void onClientUnlinked(void* cookie) {
    delete static_cast<DeathCookie*>(cookie);
}
}  // namespace

void onClientDeath(void* cookie) {
    ALOGI("FingerprintService has died");
    auto* deathCookie = static_cast<DeathCookie*>(cookie);
    if (!deathCookie) {
        return;
    }
    if (auto session = deathCookie->session.lock(); session && !session->isClosed()) {
        session->close();
    }
}

Session::Session(fingerprint_device_t* device, UdfpsHandler* udfpsHandler, int userId,
                 std::shared_ptr<ISessionCallback> cb, LockoutTracker& lockoutTracker)
    : mDevice(device),
      mLockoutTracker(lockoutTracker),
      mUserId(userId),
      mCb(cb),
      mUdfpsHandler(udfpsHandler) {
    mDeathRecipient = AIBinder_DeathRecipient_new(onClientDeath);
    AIBinder_DeathRecipient_setOnUnlinked(mDeathRecipient, onClientUnlinked);
    mWorkerThread = std::thread(&Session::workerLoop, this);

    if (mDevice) {
        auto path = std::format("/data/vendor_de/{}/fpdata/", userId);
        mDevice->set_active_group(mDevice, mUserId, path.c_str());
    }
}

Session::~Session() {
    {
        std::lock_guard<std::mutex> lock(mLockoutMutex);
        mIsLockoutTimerAborted = true;
    }
    mLockoutCv.notify_all();
    if (mLockoutTimerThread.joinable()) {
        mLockoutTimerThread.join();
    }

    {
        std::lock_guard<std::mutex> lock(mTaskMutex);
        mStopWorker = true;
    }
    mTaskCv.notify_all();
    if (mWorkerThread.joinable()) {
        mWorkerThread.join();
    }

    if (mDeathRecipient) {
        AIBinder_DeathRecipient_delete(mDeathRecipient);
        mDeathRecipient = nullptr;
    }
}

void Session::scheduleCallback(std::function<void()> cb) {
    {
        std::lock_guard<std::mutex> lock(mTaskMutex);
        if (mStopWorker) {
            return;
        }
        mTasks.push(std::move(cb));
    }
    mTaskCv.notify_one();
}

void Session::workerLoop() {
    while (true) {
        std::function<void()> task;
        {
            std::unique_lock<std::mutex> lock(mTaskMutex);
            mTaskCv.wait(lock, [this]() { return !mTasks.empty() || mStopWorker; });
            if (mTasks.empty() && mStopWorker) {
                return;
            }
            task = std::move(mTasks.front());
            mTasks.pop();
        }
        if (task) {
            task();
        }
    }
}

ndk::ScopedAStatus Session::generateChallenge() {
    if (!mDevice) {
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onError(Error::HW_UNAVAILABLE, 0); });
        return ndk::ScopedAStatus::ok();
    }
#ifndef IMPL_V2
    uint64_t challenge = mDevice->pre_enroll(mDevice);
    auto cb = mCb;
    scheduleCallback([cb, challenge]() { cb->onChallengeGenerated(challenge); });
#else
    uint64_t challenge = mDevice->generate_challenge(mDevice);
#endif
    ALOGI("generateChallenge: %ld", challenge);

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::revokeChallenge(int64_t challenge) {
    ALOGI("revokeChallenge: %ld", challenge);
    if (!mDevice) {
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onError(Error::HW_UNAVAILABLE, 0); });
        return ndk::ScopedAStatus::ok();
    }

#ifndef IMPL_V2
    mDevice->post_enroll(mDevice);
    auto cb = mCb;
    scheduleCallback([cb, challenge]() { cb->onChallengeRevoked(challenge); });
#else
    mDevice->revoke_challenge(mDevice, challenge);
#endif

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::enroll(const HardwareAuthToken& hat,
                                   std::shared_ptr<ICancellationSignal>* out) {
    *out = SharedRefBase::make<CancellationSignal>(ref<Session>());
    if (!mDevice) {
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onError(Error::HW_UNAVAILABLE, 0); });
        return ndk::ScopedAStatus::ok();
    }
    mClosed.store(false);
    {
        std::lock_guard<std::mutex> lock(mEnrollMutex);
        mEnrollInitialRemaining = 0;
    }
    hw_auth_token_t authToken = {};
    translate(hat, authToken);
#ifndef IMPL_V2
    int error = mDevice->enroll(mDevice, &authToken, mUserId, 60);
#else
    int error = mDevice->enroll(mDevice, &authToken);
#endif
    if (error) {
        ALOGE("enroll failed: %d", error);
        auto cb = mCb;
        scheduleCallback([cb, error]() { cb->onError(Error::UNABLE_TO_PROCESS, error); });
    }

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::authenticate(int64_t operationId,
                                         std::shared_ptr<ICancellationSignal>* out) {
    *out = SharedRefBase::make<CancellationSignal>(ref<Session>());
    if (!mDevice) {
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onError(Error::HW_UNAVAILABLE, 0); });
        return ndk::ScopedAStatus::ok();
    }
    mClosed.store(false);
    if (checkSensorLockout()) {
        return ndk::ScopedAStatus::ok();
    }
#ifndef IMPL_V2
    int error = mDevice->authenticate(mDevice, operationId, mUserId);
#else
    int error = mDevice->authenticate(mDevice, operationId);
#endif
    if (error) {
        ALOGE("authenticate failed: %d", error);
        auto cb = mCb;
        scheduleCallback([cb, error]() { cb->onError(Error::UNABLE_TO_PROCESS, error); });
    }

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::detectInteraction(std::shared_ptr<ICancellationSignal>* out) {
    ALOGD("Detect interaction is not supported");
    auto cb = mCb;
    scheduleCallback([cb]() { cb->onError(Error::UNABLE_TO_PROCESS, 0 /* vendorCode */); });

    *out = SharedRefBase::make<CancellationSignal>(ref<Session>());
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::enumerateEnrollments() {
    if (!mDevice) {
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onError(Error::HW_UNAVAILABLE, 0); });
        return ndk::ScopedAStatus::ok();
    }
    mClosed.store(false);
    {
        std::lock_guard<std::mutex> lock(mEnumerateMutex);
        mEnumeratedEnrollments.clear();
    }
    int error = mDevice->enumerate(mDevice);
    if (error) {
        ALOGE("enumerate failed: %d", error);
    }

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::removeEnrollments(const std::vector<int32_t>& enrollmentIds) {
    ALOGI("removeEnrollments, size: %zu", enrollmentIds.size());
    if (!mDevice) {
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onEnrollmentsRemoved({}); });
        return ndk::ScopedAStatus::ok();
    }
    mClosed.store(false);

#ifndef IMPL_V2
    if (enrollmentIds.empty()) {
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onEnrollmentsRemoved({}); });
        return ndk::ScopedAStatus::ok();
    }
    bool anySucceeded = false;
    for (int32_t fid : enrollmentIds) {
        int error = mDevice->remove(mDevice, mUserId, fid);
        if (error) {
            ALOGE("remove failed: %d", error);
        } else {
            anySucceeded = true;
        }
    }
    if (!anySucceeded) {
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onEnrollmentsRemoved({}); });
    }
#else
    if (enrollmentIds.empty()) {
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onEnrollmentsRemoved({}); });
        return ndk::ScopedAStatus::ok();
    }
    std::vector<uint32_t> fids(enrollmentIds.begin(), enrollmentIds.end());
    int error = mDevice->remove(mDevice, fids.data(), static_cast<uint32_t>(fids.size()));
    if (error) {
        ALOGE("Failed to remove enrollments: %d", error);
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onEnrollmentsRemoved({}); });
    }
#endif
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::getAuthenticatorId() {
    if (!mDevice) {
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onError(Error::HW_UNAVAILABLE, 0); });
        return ndk::ScopedAStatus::ok();
    }
    uint64_t auth_id = mDevice->get_authenticator_id(mDevice);
    ALOGI("getAuthenticatorId: %ld", auth_id);
#ifndef IMPL_V2
    auto cb = mCb;
    scheduleCallback([cb, auth_id]() { cb->onAuthenticatorIdRetrieved(auth_id); });
#endif
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::invalidateAuthenticatorId() {
    if (!mDevice) {
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onError(Error::HW_UNAVAILABLE, 0); });
        return ndk::ScopedAStatus::ok();
    }
#ifndef IMPL_V2
    uint64_t auth_id = mDevice->get_authenticator_id(mDevice);
    auto cb = mCb;
    scheduleCallback([cb, auth_id]() { cb->onAuthenticatorIdInvalidated(auth_id); });
#else
    uint64_t auth_id = mDevice->invalidate_authenticator_id(mDevice);
#endif
    ALOGI("invalidateAuthenticatorId: %ld", auth_id);
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::resetLockout(const HardwareAuthToken& hat) {
#ifdef IMPL_V2
    if (mDevice) {
        hw_auth_token_t authToken = {};
        translate(hat, authToken);

        int resetResult = mDevice->reset_lockout(mDevice, &authToken);
        if (resetResult != 0) {
            ALOGE("Failed to reset lockout: %d", resetResult);
        }
    }
#else
    (void)hat;
#endif

    {
        std::lock_guard<std::mutex> lock(mLockoutMutex);
        if (mIsLockoutTimerStarted) {
            mIsLockoutTimerAborted = true;
        }
    }
    mLockoutCv.notify_all();
    clearLockout(true);

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::onPointerDown(int32_t /*pointerId*/, int32_t x, int32_t y, float minor,
                                          float major) {
    if (mUdfpsHandler) {
        mUdfpsHandler->onFingerDown(x, y, minor, major);
    }
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::onPointerUp(int32_t /*pointerId*/) {
    if (mUdfpsHandler) {
        mUdfpsHandler->onFingerUp();
    }

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::onUiReady() {
    // TODO: stub

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::authenticateWithContext(
        int64_t operationId, const common::OperationContext& /*context*/,
        std::shared_ptr<common::ICancellationSignal>* out) {
    return authenticate(operationId, out);
}

ndk::ScopedAStatus Session::enrollWithContext(const keymaster::HardwareAuthToken& hat,
                                              const common::OperationContext& /*context*/,
                                              std::shared_ptr<common::ICancellationSignal>* out) {
    return enroll(hat, out);
}

ndk::ScopedAStatus Session::detectInteractionWithContext(
        const common::OperationContext& /*context*/,
        std::shared_ptr<common::ICancellationSignal>* out) {
    return detectInteraction(out);
}

ndk::ScopedAStatus Session::onPointerDownWithContext(const PointerContext& context) {
    return onPointerDown(context.pointerId, context.x, context.y, context.minor, context.major);
}

ndk::ScopedAStatus Session::onPointerUpWithContext(const PointerContext& context) {
    return onPointerUp(context.pointerId);
}

ndk::ScopedAStatus Session::onContextChanged(const common::OperationContext& /*context*/) {
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::onPointerCancelWithContext(const PointerContext& /*context*/) {
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::setIgnoreDisplayTouches(bool /*shouldIgnore*/) {
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::cancel() {
    if (mClosed || !mDevice) {
        return ndk::ScopedAStatus::ok();
    }

    if (mUdfpsHandler) {
        mUdfpsHandler->cancel();
    }

    int ret = mDevice->cancel(mDevice);

    if (ret != 0) {
        return ndk::ScopedAStatus::fromServiceSpecificError(ret);
    }

    // The legacy HAL reports FINGERPRINT_ERROR_CANCELED through its notify
    // callback. Sending another callback here races that notification and can
    // deliver an error after the framework has already destroyed the client.
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Session::close() {
    if (mClosed.exchange(true)) {
        return ndk::ScopedAStatus::ok();
    }
    {
        std::lock_guard<std::mutex> lock(mLockoutMutex);
        mIsLockoutTimerAborted = true;
    }
    mLockoutCv.notify_all();
    if (mUdfpsHandler) {
        mUdfpsHandler->cancel();
    }
    if (mDevice) {
        mDevice->cancel(mDevice);
    }
    auto cb = mCb;
    scheduleCallback([cb]() { cb->onSessionClosed(); });
    return ndk::ScopedAStatus::ok();
}

binder_status_t Session::linkToDeath(AIBinder* binder) {
    auto* cookie = new DeathCookie{ref<Session>()};
    binder_status_t status = AIBinder_linkToDeath(binder, mDeathRecipient, cookie);
    if (status != STATUS_OK) {
        delete cookie;
    }
    return status;
}

bool Session::isClosed() {
    return mClosed;
}

// Translate from errors returned by traditional HAL (see fingerprint.h) to
// AIDL-compliant Error
Error Session::VendorErrorFilter(int32_t error, int32_t* vendorCode) {
    *vendorCode = 0;

    switch (error) {
        case FINGERPRINT_ERROR_HW_UNAVAILABLE:
            return Error::HW_UNAVAILABLE;
        case FINGERPRINT_ERROR_UNABLE_TO_PROCESS:
            return Error::UNABLE_TO_PROCESS;
        case FINGERPRINT_ERROR_TIMEOUT:
            return Error::TIMEOUT;
        case FINGERPRINT_ERROR_NO_SPACE:
            return Error::NO_SPACE;
        case FINGERPRINT_ERROR_CANCELED:
            return Error::CANCELED;
        case FINGERPRINT_ERROR_UNABLE_TO_REMOVE:
            return Error::UNABLE_TO_REMOVE;
        case FINGERPRINT_ERROR_LOCKOUT: {
            *vendorCode = FINGERPRINT_ERROR_LOCKOUT;
            return Error::VENDOR;
        }
        default:
            if (error >= FINGERPRINT_ERROR_VENDOR_BASE) {
                // vendor specific code.
                *vendorCode = error - FINGERPRINT_ERROR_VENDOR_BASE;
                return Error::VENDOR;
            }
    }
    ALOGE("Unknown error from fingerprint vendor library: %d", error);
    return Error::UNABLE_TO_PROCESS;
}

// Translate acquired messages returned by traditional HAL (see fingerprint.h)
// to AIDL-compliant AcquiredInfo
AcquiredInfo Session::VendorAcquiredFilter(int32_t info, int32_t* vendorCode) {
    *vendorCode = 0;

    switch (info) {
        case FINGERPRINT_ACQUIRED_GOOD:
            return AcquiredInfo::GOOD;
        case FINGERPRINT_ACQUIRED_PARTIAL:
            return AcquiredInfo::PARTIAL;
        case FINGERPRINT_ACQUIRED_INSUFFICIENT:
            return AcquiredInfo::INSUFFICIENT;
        case FINGERPRINT_ACQUIRED_IMAGER_DIRTY:
            return AcquiredInfo::SENSOR_DIRTY;
        case FINGERPRINT_ACQUIRED_TOO_SLOW:
            return AcquiredInfo::TOO_SLOW;
        case FINGERPRINT_ACQUIRED_TOO_FAST:
            return AcquiredInfo::TOO_FAST;
        default:
            if (info >= FINGERPRINT_ACQUIRED_VENDOR_BASE) {
                // vendor specific code.
                *vendorCode = info - FINGERPRINT_ACQUIRED_VENDOR_BASE;
                return AcquiredInfo::VENDOR;
            }
    }
    ALOGE("Unknown acquired message from fingerprint vendor library: %d", info);
    return AcquiredInfo::UNKNOWN;
}

bool Session::checkSensorLockout() {
    LockoutTracker::LockoutMode lockoutMode;
    int64_t timeLeft = 0;
    {
        std::lock_guard<std::mutex> lock(mLockoutMutex);
        lockoutMode = mLockoutTracker.getMode();
        if (lockoutMode == LockoutTracker::LockoutMode::kPermanent) {
            mIsLockoutTimerAborted = true;
        } else if (lockoutMode == LockoutTracker::LockoutMode::kTimed) {
            timeLeft = mLockoutTracker.getLockoutTimeLeft();
        }
    }

    if (lockoutMode == LockoutTracker::LockoutMode::kPermanent) {
        ALOGE("Fail: lockout permanent");
        mLockoutCv.notify_all();
        auto cb = mCb;
        scheduleCallback([cb]() { cb->onLockoutPermanent(); });
        return true;
    }
    if (lockoutMode == LockoutTracker::LockoutMode::kTimed) {
        ALOGE("Fail: lockout timed: %ld", timeLeft);
        auto cb = mCb;
        scheduleCallback([cb, timeLeft]() { cb->onLockoutTimed(timeLeft); });
        startLockoutTimer(timeLeft);
        return true;
    }
    return false;
}

void Session::clearLockout(bool clearAttemptCounter) {
    {
        std::lock_guard<std::mutex> lock(mLockoutMutex);
        mLockoutTracker.reset(clearAttemptCounter);
    }
    auto cb = mCb;
    scheduleCallback([cb]() { cb->onLockoutCleared(); });
}

void Session::startLockoutTimer(int64_t timeout) {
    std::thread oldThread;
    {
        std::lock_guard<std::mutex> lock(mLockoutMutex);
        if (mIsLockoutTimerStarted) {
            return;
        }
        oldThread = std::move(mLockoutTimerThread);
        mIsLockoutTimerStarted = true;
        mIsLockoutTimerAborted = false;
        mLockoutTimerThread = std::thread([this, timeout]() {
            std::unique_lock<std::mutex> lk(mLockoutMutex);
            mLockoutCv.wait_for(lk, std::chrono::milliseconds(timeout),
                                [this]() { return mIsLockoutTimerAborted; });
            bool shouldClear = !mIsLockoutTimerAborted && !mClosed &&
                               mLockoutTracker.getMode() == LockoutTracker::LockoutMode::kTimed;
            if (shouldClear) {
                mLockoutTracker.reset(false);
            }
            mIsLockoutTimerStarted = false;
            mIsLockoutTimerAborted = false;
            lk.unlock();
            if (shouldClear) {
                auto cb = mCb;
                scheduleCallback([cb]() { cb->onLockoutCleared(); });
            }
        });
    }
    if (oldThread.joinable()) {
        oldThread.join();
    }
}

void Session::notify(const fingerprint_msg_t* msg) {
    if (mClosed || msg == nullptr) {
        return;
    }
    // const uint64_t devId = reinterpret_cast<uint64_t>(mDevice);
    switch (msg->type) {
        case FINGERPRINT_ERROR: {
            int32_t vendorCode = 0;
            Error result = VendorErrorFilter(msg->data.error, &vendorCode);
            ALOGD("onError(%hhd, %d)", result, vendorCode);
            mCb->onError(result, vendorCode);
            if (msg->data.error == FINGERPRINT_ERROR_UNABLE_TO_REMOVE) {
                mCb->onEnrollmentsRemoved({});
            }
        } break;
        case FINGERPRINT_ACQUIRED: {
            int32_t vendorCode = 0;
            AcquiredInfo result =
                    VendorAcquiredFilter(msg->data.acquired.acquired_info, &vendorCode);
            ALOGD("onAcquired(%hhd, %d)", result, vendorCode);
            if (mUdfpsHandler) {
                mUdfpsHandler->onAcquired(static_cast<int32_t>(result), vendorCode);
            }
            // don't process vendor messages further since frameworks try to disable
            // udfps display mode on vendor acquired messages but our sensors send a
            // vendor message during processing...
            if (!mUdfpsHandler || result != AcquiredInfo::VENDOR) {
                mCb->onAcquired(result, vendorCode);
            }
        } break;
        case FINGERPRINT_TEMPLATE_ENROLLING: {
            constexpr int32_t kMaxEnrollRemaining = 19;
            int32_t rem = msg->data.enroll.samples_remaining;
            if (rem > 0) {
                std::lock_guard<std::mutex> lock(mEnrollMutex);
                if (mEnrollInitialRemaining == 0) {
                    mEnrollInitialRemaining = rem;
                }
                if (mEnrollInitialRemaining > kMaxEnrollRemaining) {
                    rem = (rem * kMaxEnrollRemaining + mEnrollInitialRemaining - 1) /
                          mEnrollInitialRemaining;
                    if (rem <= 0) {
                        rem = 1;
                    }
                }
            } else {
                std::lock_guard<std::mutex> lock(mEnrollMutex);
                mEnrollInitialRemaining = 0;
            }
#ifndef IMPL_V2
            ALOGD("onEnrollResult(fid=%d, gid=%d, rem=%d, scaled=%d)", msg->data.enroll.finger.fid,
                  msg->data.enroll.finger.gid, msg->data.enroll.samples_remaining, rem);
#else
            ALOGD("onEnrollResult(fid=%d, rem=%d, scaled=%d)", msg->data.enroll.finger.fid,
                  msg->data.enroll.samples_remaining, rem);
#endif
            mCb->onEnrollmentProgress(msg->data.enroll.finger.fid, rem);

        } break;
        case FINGERPRINT_TEMPLATE_REMOVED: {
#ifndef IMPL_V2
            ALOGD("onRemove(fid=%d, gid=%d, rem=%d)", msg->data.removed.finger.fid,
                  msg->data.removed.finger.gid, msg->data.removed.remaining_templates);
            std::vector<int> enrollments;
            enrollments.push_back(msg->data.removed.finger.fid);
            mCb->onEnrollmentsRemoved(enrollments);
#else
            std::vector<int32_t> enrollments;
            enrollments.reserve(NUM_FINGERS);
            for (unsigned int i = 0; i < NUM_FINGERS; i++) {
                int32_t fid = msg->data.removed.fingers[i].fid;
                if (!fid) break;
                ALOGD("onRemove(fid=%d)", fid);
                enrollments.push_back(fid);
            }
            mCb->onEnrollmentsRemoved(enrollments);
#endif
        } break;
        case FINGERPRINT_AUTHENTICATED: {
#ifndef IMPL_V2
            ALOGD("onAuthenticated(fid=%d, gid=%d)", msg->data.authenticated.finger.fid,
                  msg->data.authenticated.finger.gid);
#else
            ALOGD("onAuthenticated(fid=%d)", msg->data.authenticated.finger.fid);
#endif
            if (msg->data.authenticated.finger.fid != 0) {
                const hw_auth_token_t hat = msg->data.authenticated.hat;
                HardwareAuthToken authToken;
                translate(hat, authToken);

                if (mUdfpsHandler) {
                    mUdfpsHandler->onAuthenticationSucceeded();
                }
                mCb->onAuthenticationSucceeded(msg->data.authenticated.finger.fid, authToken);
                {
                    std::lock_guard<std::mutex> lock(mLockoutMutex);
                    mLockoutTracker.reset(true);
                }
            } else {
                if (mUdfpsHandler) {
                    mUdfpsHandler->onAuthenticationFailed();
                }
                mCb->onAuthenticationFailed();
                {
                    std::lock_guard<std::mutex> lock(mLockoutMutex);
                    mLockoutTracker.addFailedAttempt();
                }
                checkSensorLockout();
            }
        } break;
        case FINGERPRINT_TEMPLATE_ENUMERATING: {
#ifndef IMPL_V2
            ALOGD("onEnumerate(fid=%d, gid=%d, rem=%d)", msg->data.enumerated.finger.fid,
                  msg->data.enumerated.finger.gid, msg->data.enumerated.remaining_templates);
            std::vector<int32_t> enrollments;
            bool done = false;
            {
                std::lock_guard<std::mutex> lock(mEnumerateMutex);
                if (msg->data.enumerated.finger.fid != 0) {
                    mEnumeratedEnrollments.push_back(msg->data.enumerated.finger.fid);
                }
                if (msg->data.enumerated.remaining_templates == 0) {
                    enrollments.swap(mEnumeratedEnrollments);
                    done = true;
                }
            }
            if (done) {
                mCb->onEnrollmentsEnumerated(enrollments);
            }
#else
            std::vector<int32_t> enrollments;
            enrollments.reserve(NUM_FINGERS);
            for (unsigned int i = 0; i < NUM_FINGERS; i++) {
                int32_t fid = msg->data.enumerated.fingers[i].fid;
                if (!fid) break;
                ALOGD("onEnumerate(fid=%d)", fid);
                enrollments.push_back(fid);
            }
            mCb->onEnrollmentsEnumerated(enrollments);
#endif
        } break;
#ifdef IMPL_V2
        case FINGERPRINT_CHALLENGE_GENERATED: {
            ALOGD("onChallengeGenerated(%lu)", msg->data.challenge.value);
            mCb->onChallengeGenerated(msg->data.challenge.value);
        } break;
        case FINGERPRINT_CHALLENGE_REVOKED: {
            ALOGD("onChallengeRevoked(%lu)", msg->data.challenge.value);
            mCb->onChallengeRevoked(msg->data.challenge.value);
        } break;
        case FINGERPRINT_AUTHENTICATOR_ID_RETRIEVED: {
            ALOGD("onAuthenticatorIdRetrieved(%lu)", msg->data.authenticator.id);
            mCb->onAuthenticatorIdRetrieved(msg->data.authenticator.id);
        } break;
        case FINGERPRINT_AUTHENTICATOR_ID_INVALIDATED: {
            ALOGD("onAuthenticatorIdInvalidated(%lu)", msg->data.authenticator.id);
            mCb->onAuthenticatorIdInvalidated(msg->data.authenticator.id);
        } break;
        case FINGERPRINT_RESET_LOCKOUT: {
            ALOGD("onLockoutCleared");
            clearLockout(true);
        } break;
#endif
    }
}

}  // namespace aidl::android::hardware::biometrics::fingerprint
