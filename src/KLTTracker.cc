#include "KLTTracker.h"
#include <opencv2/imgproc/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace ORB_SLAM3
{

KLTTracker::KLTTracker(int maxLevel, int winSize, float fbThreshold, float minEigThreshold)
    : mCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.01)
{
    SetParameters(maxLevel, winSize, fbThreshold, minEigThreshold);
}

void KLTTracker::SetParameters(int maxLevel, int winSize, float fbThreshold, float minEigThreshold)
{
    mMaxLevel = maxLevel;
    mWinSize = cv::Size(winSize, winSize);
    mFBThreshold = fbThreshold;
    mMinEigThreshold = minEigThreshold;
}

void KLTTracker::BuildPyramid(const cv::Mat &im, std::vector<cv::Mat> &vPyr) const
{
    cv::buildOpticalFlowPyramid(im, vPyr, mWinSize, mMaxLevel);
}

void KLTTracker::Track(
    const std::vector<cv::Mat> &vPyrPrev,
    const std::vector<cv::Mat> &vPyrCurr,
    const std::vector<cv::Point2f> &vPrevPts,
    std::vector<cv::Point2f> &vCurrPts,
    std::vector<bool> &vbTracked,
    const std::vector<cv::Point2f> *pvGuess) const
{
    vCurrPts.clear();
    vbTracked.assign(vPrevPts.size(), false);

    if(vPrevPts.empty() || vPyrPrev.empty() || vPyrCurr.empty())
        return;

    // Forward: previous -> current, from the predicted positions if given
    std::vector<uchar> status;
    std::vector<float> err;
    int flags = 0;
    if(pvGuess && pvGuess->size()==vPrevPts.size())
    {
        vCurrPts = *pvGuess;
        flags = cv::OPTFLOW_USE_INITIAL_FLOW;
    }
    cv::calcOpticalFlowPyrLK(vPyrPrev, vPyrCurr, vPrevPts, vCurrPts, status, err,
                             mWinSize, mMaxLevel, mCriteria, flags, mMinEigThreshold);

    // Backward: current -> previous, starting from the known previous position
    std::vector<cv::Point2f> vBackPts = vPrevPts;
    std::vector<uchar> statusBack;
    if(mFBThreshold > 0)
    {
        cv::calcOpticalFlowPyrLK(vPyrCurr, vPyrPrev, vCurrPts, vBackPts, statusBack, err,
                                 mWinSize, mMaxLevel, mCriteria, cv::OPTFLOW_USE_INITIAL_FLOW, mMinEigThreshold);
    }

    const cv::Size imSize = vPyrCurr[0].size();
    for(size_t i = 0; i < vPrevPts.size(); i++)
    {
        if(!status[i])
            continue;

        const cv::Point2f &pt = vCurrPts[i];
        if(pt.x < 0 || pt.y < 0 || pt.x >= imSize.width || pt.y >= imSize.height)
            continue;

        if(mFBThreshold > 0)
        {
            if(!statusBack[i])
                continue;
            const cv::Point2f d = vBackPts[i] - vPrevPts[i];
            if(d.x*d.x + d.y*d.y > mFBThreshold*mFBThreshold)
                continue;
        }

        vbTracked[i] = true;
    }
}

void KLTTracker::BuildPlainPyramid(const cv::Mat &im, std::vector<cv::Mat> &vPyr) const
{
    cv::buildPyramid(im, vPyr, mMaxLevel);
}

namespace
{
// Bilinear interpolation; (x, y) must satisfy InsideForInterp
inline float Interp(const cv::Mat &im, const float x, const float y)
{
    const int x0 = static_cast<int>(std::floor(x));
    const int y0 = static_cast<int>(std::floor(y));
    const float ax = x - x0;
    const float ay = y - y0;
    const uchar* r0 = im.ptr<uchar>(y0);
    const uchar* r1 = im.ptr<uchar>(y0+1);
    return (1.f-ay)*((1.f-ax)*r0[x0] + ax*r0[x0+1]) + ay*((1.f-ax)*r1[x0] + ax*r1[x0+1]);
}

inline bool InsideForInterp(const cv::Mat &im, const float x, const float y)
{
    return x >= 0.f && y >= 0.f && x < im.cols - 1 && y < im.rows - 1;
}
}

bool KLTTracker::AlignAffinePatch(
    const std::vector<cv::Mat> &vPyrRef,
    int levelRef,
    const cv::Point2f &ptRef,
    const cv::Matx22f &A_cur_ref,
    const std::vector<cv::Mat> &vPyrCurr,
    cv::Point2f &ptCur,
    float maxShift,
    float maxResidual,
    float gain) const
{
    const int P = 8;          // patch size
    const int H = P/2;        // half patch
    const int S = P + 2;      // patch with a 1-pixel border for the gradients
    const float minPatchEig = 4.f;   // smallest gradient eigenvalue per pixel (intensity^2)

    if(vPyrRef.empty() || vPyrCurr.empty())
        return false;
    levelRef = std::max(0, std::min(levelRef, static_cast<int>(vPyrRef.size())-1));

    const float det = A_cur_ref(0,0)*A_cur_ref(1,1) - A_cur_ref(0,1)*A_cur_ref(1,0);
    if(!(det > 0.f) || !std::isfinite(det))
        return false;

    // The optical flow pyramid interleaves images and gradients when built with gradients
    const int pyrStep = (vPyrCurr.size() > 1 && vPyrCurr[1].type() == CV_16SC2) ? 2 : 1;
    const int nLevelsCurr = static_cast<int>(vPyrCurr.size())/pyrStep;

    // Search level: one reference pixel (at levelRef) should cover about one current pixel
    const float scaleRef = static_cast<float>(1 << levelRef);
    float D = det*scaleRef*scaleRef;
    int level = 0;
    while(D > 3.f && level < nLevelsCurr-1)
    {
        D *= 0.25f;
        level++;
    }
    const cv::Mat &imCur = vPyrCurr[level*pyrStep];
    const cv::Mat &imRef = vPyrRef[levelRef];
    const float scaleCur = static_cast<float>(1 << level);

    // Reference patch warped into the current view (sampled on the current search level grid)
    const cv::Matx22f A_ref_cur = A_cur_ref.inv();
    float ref[S*S];
    for(int y=0; y<S; y++)
    {
        for(int x=0; x<S; x++)
        {
            const cv::Vec2f oCur((x-H-1)*scaleCur, (y-H-1)*scaleCur);
            const cv::Vec2f oRef = A_ref_cur*oCur;
            const float xr = (ptRef.x + oRef[0])/scaleRef;
            const float yr = (ptRef.y + oRef[1])/scaleRef;
            if(!InsideForInterp(imRef, xr, yr))
                return false;
            ref[y*S+x] = gain*Interp(imRef, xr, yr);
        }
    }

    // Template gradients and the Hessian of [dx, dy, 1] (translation + intensity offset)
    float tpl[P*P], gx[P*P], gy[P*P];
    cv::Matx33f Hs = cv::Matx33f::zeros();
    for(int y=0, k=0; y<P; y++)
    {
        for(int x=0; x<P; x++, k++)
        {
            const int i = (y+1)*S + (x+1);
            tpl[k] = ref[i];
            gx[k] = 0.5f*(ref[i+1] - ref[i-1]);
            gy[k] = 0.5f*(ref[i+S] - ref[i-S]);
            const cv::Vec3f J(gx[k], gy[k], 1.f);
            Hs += J*J.t();
        }
    }
    const float a = Hs(0,0)/(P*P), b = Hs(0,1)/(P*P), c = Hs(1,1)/(P*P);
    const float minEig = 0.5f*(a + c - std::sqrt((a-c)*(a-c) + 4.f*b*b));
    if(minEig < minPatchEig)
        return false;
    bool bInvertible = false;
    const cv::Matx33f Hinv = Hs.inv(cv::DECOMP_LU, &bInvertible);
    if(!bInvertible)
        return false;

    // Inverse compositional Gauss-Newton on the current search level
    float u = ptCur.x/scaleCur;
    float v = ptCur.y/scaleCur;
    float meanDiff = 0.f;
    bool bConverged = false;
    for(int iter=0; iter<20; iter++)
    {
        if(!InsideForInterp(imCur, u-H, v-H) || !InsideForInterp(imCur, u+H, v+H))
            return false;
        cv::Vec3f Jres(0.f, 0.f, 0.f);
        for(int y=0, k=0; y<P; y++)
        {
            for(int x=0; x<P; x++, k++)
            {
                const float res = Interp(imCur, u-H+x, v-H+y) - tpl[k] + meanDiff;
                Jres[0] -= res*gx[k];
                Jres[1] -= res*gy[k];
                Jres[2] -= res;
            }
        }
        const cv::Vec3f upd = Hinv*Jres;
        if(!std::isfinite(upd[0]) || !std::isfinite(upd[1]))
            return false;
        u += upd[0];
        v += upd[1];
        meanDiff += upd[2];
        if(upd[0]*upd[0] + upd[1]*upd[1] < 0.03f*0.03f)
        {
            bConverged = true;
            break;
        }
    }
    if(!bConverged)
        return false;
    if(!InsideForInterp(imCur, u-H, v-H) || !InsideForInterp(imCur, u+H, v+H))
        return false;

    // Mean absolute residual after the intensity offset
    float sumAbs = 0.f;
    for(int y=0, k=0; y<P; y++)
        for(int x=0; x<P; x++, k++)
            sumAbs += std::fabs(Interp(imCur, u-H+x, v-H+y) - tpl[k] + meanDiff);
    if(sumAbs/(P*P) > maxResidual)
        return false;

    const cv::Point2f result(u*scaleCur, v*scaleCur);
    const cv::Point2f shift = result - ptCur;
    if(shift.x*shift.x + shift.y*shift.y > maxShift*maxShift)
        return false;

    ptCur = result;
    return true;
}

void KLTTracker::TrackStereo(
    const std::vector<cv::Mat> &vPyrLeft,
    const std::vector<cv::Mat> &vPyrRight,
    const std::vector<cv::Point2f> &vLeftPts,
    const std::vector<float> &vuRightGuess,
    std::vector<float> &vuRight) const
{
    vuRight.assign(vLeftPts.size(), -1.0f);

    if(vLeftPts.empty() || vPyrLeft.empty() || vPyrRight.empty())
        return;

    // In a rectified pair the match is on the same row; start from the expected disparity
    std::vector<cv::Point2f> vRightPts(vLeftPts.size());
    for(size_t i = 0; i < vLeftPts.size(); i++)
    {
        const float uR = (vuRightGuess[i] >= 0) ? vuRightGuess[i] : vLeftPts[i].x;
        vRightPts[i] = cv::Point2f(uR, vLeftPts[i].y);
    }

    std::vector<uchar> status;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(vPyrLeft, vPyrRight, vLeftPts, vRightPts, status, err,
                             mWinSize, mMaxLevel, mCriteria, cv::OPTFLOW_USE_INITIAL_FLOW, mMinEigThreshold);

    for(size_t i = 0; i < vLeftPts.size(); i++)
    {
        if(!status[i])
            continue;
        if(std::fabs(vRightPts[i].y - vLeftPts[i].y) > mMaxRowDiff)
            continue;
        if(vRightPts[i].x < 0 || vLeftPts[i].x - vRightPts[i].x <= 0)
            continue;

        vuRight[i] = vRightPts[i].x;
    }
}

} // namespace ORB_SLAM3
