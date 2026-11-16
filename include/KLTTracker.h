#ifndef KLTTRACKER_H
#define KLTTRACKER_H

#include <opencv2/core/core.hpp>
#include <opencv2/video/tracking.hpp>
#include <vector>

namespace ORB_SLAM3
{

class KLTTracker
{
public:
    KLTTracker(int maxLevel = 3, int winSize = 21, float fbThreshold = 1.0f, float minEigThreshold = 1e-4f);

    // Build the image pyramid used by the optical flow, so it can be shared between calls
    void BuildPyramid(const cv::Mat &im, std::vector<cv::Mat> &vPyr) const;

    // Track points from the previous to the current image with pyramidal LK.
    // A point is accepted if LK converges, it stays inside the image and it
    // passes the forward-backward check (tracking it back lands near where it started).
    void Track(
        const std::vector<cv::Mat> &vPyrPrev,
        const std::vector<cv::Mat> &vPyrCurr,
        const std::vector<cv::Point2f> &vPrevPts,
        std::vector<cv::Point2f> &vCurrPts,
        std::vector<bool> &vbTracked
    ) const;

    // Track points from the left to the right image of a rectified stereo pair.
    // vuRightGuess is the expected right x coordinate (negative if unknown).
    // vuRight is the tracked right x coordinate, or -1 if the match is rejected
    // (LK failed, the rows differ too much or the disparity is not positive).
    void TrackStereo(
        const std::vector<cv::Mat> &vPyrLeft,
        const std::vector<cv::Mat> &vPyrRight,
        const std::vector<cv::Point2f> &vLeftPts,
        const std::vector<float> &vuRightGuess,
        std::vector<float> &vuRight
    ) const;

    void SetParameters(int maxLevel, int winSize, float fbThreshold, float minEigThreshold);

private:
    int mMaxLevel;
    cv::Size mWinSize;
    float mFBThreshold;
    float mMinEigThreshold;
    cv::TermCriteria mCriteria;

    // Maximum row difference between the left and the right point of a stereo match
    static constexpr float mMaxRowDiff = 2.0f;
};

} // namespace ORB_SLAM3

#endif // KLTTRACKER_H
