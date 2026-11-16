#include "KLTTracker.h"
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
    std::vector<bool> &vbTracked) const
{
    vCurrPts.clear();
    vbTracked.assign(vPrevPts.size(), false);

    if(vPrevPts.empty() || vPyrPrev.empty() || vPyrCurr.empty())
        return;

    // Forward: previous -> current
    std::vector<uchar> status;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(vPyrPrev, vPyrCurr, vPrevPts, vCurrPts, status, err,
                             mWinSize, mMaxLevel, mCriteria, 0, mMinEigThreshold);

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
