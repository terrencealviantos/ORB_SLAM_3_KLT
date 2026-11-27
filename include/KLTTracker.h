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
    // pvGuess (optional): predicted positions in the current image to start from
    // (otherwise the search starts at the previous position).
    void Track(
        const std::vector<cv::Mat> &vPyrPrev,
        const std::vector<cv::Mat> &vPyrCurr,
        const std::vector<cv::Point2f> &vPrevPts,
        std::vector<cv::Point2f> &vCurrPts,
        std::vector<bool> &vbTracked,
        const std::vector<cv::Point2f> *pvGuess = nullptr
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

    // Plain image pyramid (no padding, no gradients), levels 0..maxLevel, halving each level.
    // Used as the reference patches of a keyframe.
    void BuildPlainPyramid(const cv::Mat &im, std::vector<cv::Mat> &vPyr) const;

    // SVO-style feature alignment of one point.
    // The 8x8 patch around ptRef (level-0 pixels) in the reference pyramid (plain, level levelRef)
    // is warped into the current view with the affine map A_cur_ref (level-0 offsets in the
    // reference image -> level-0 offsets in the current image), at the current pyramid level whose
    // scale matches. It is then aligned in the current image (optical flow pyramid from
    // BuildPyramid) with the inverse compositional method, estimating a translation and an
    // intensity offset (gain: known brightness ratio current/reference, applied to the template).
    // ptCur holds the predicted position on input and the result on output
    // (level-0 pixels). Rejected if the patch has too little texture, the alignment does not
    // converge, the mean absolute residual exceeds maxResidual or the result is more than
    // maxShift pixels from the prediction.
    bool AlignAffinePatch(
        const std::vector<cv::Mat> &vPyrRef,
        int levelRef,
        const cv::Point2f &ptRef,
        const cv::Matx22f &A_cur_ref,
        const std::vector<cv::Mat> &vPyrCurr,
        cv::Point2f &ptCur,
        float maxShift,
        float maxResidual,
        float gain = 1.f
    ) const;

    int GetMaxLevel() const { return mMaxLevel; }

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
