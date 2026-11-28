from pathlib import Path
import shutil,subprocess
src=Path('/home/starry/isaac_openvins/open_vins-master')
dst=Path('/home/starry/isaac_openvins/landmark_tracking_source')
if not dst.exists():shutil.copytree(src,dst,ignore=shutil.ignore_patterns('.git'))
f=dst/'ov_core/src/track/TrackKLT.cpp';s=(src/'ov_core/src/track/TrackKLT.cpp').read_text()
needle='''      // Loop through and record only ones that are valid
      for (size_t i = 0; i < pts0_new.size(); i++) {'''
replacement='''      // Reject ambiguous stereo flow before it enters the feature database.
      // This uses only images: no simulator geometry, depth, or ground truth.
      std::vector<cv::Point2f> back = pts0_new;
      std::vector<uchar> back_status;
      std::vector<float> back_error;
      cv::calcOpticalFlowPyrLK(img1pyr, img0pyr, pts1_new, back, back_status, back_error,
                               win_size, pyr_levels, term_crit, cv::OPTFLOW_USE_INITIAL_FLOW);
      for (size_t i = 0; i < mask.size(); ++i) {
        if (!mask[i] || !back_status[i] || cv::norm(back[i] - pts0_new[i]) > 1.0 || error[i] > 20.0)
          mask[i] = 0;
      }

      // Loop through and record only ones that are valid
      for (size_t i = 0; i < pts0_new.size(); i++) {'''
assert s.count(needle)==1;s=s.replace(needle,replacement)
needle='''  // Normalize these points, so we can then do ransac'''
replacement='''  // Temporal forward/backward consistency rejects flow that cannot be reversed.
  std::vector<cv::Point2f> back = pts0;
  std::vector<uchar> back_status;
  std::vector<float> back_error;
  cv::calcOpticalFlowPyrLK(img1pyr, img0pyr, pts1, back, back_status, back_error,
                           win_size, pyr_levels, term_crit, cv::OPTFLOW_USE_INITIAL_FLOW);
  for (size_t i = 0; i < mask_klt.size(); ++i) {
    if (!mask_klt[i] || !back_status[i] || cv::norm(back[i] - pts0[i]) > 1.0 || error[i] > 20.0)
      mask_klt[i] = 0;
  }

  // Normalize these points, so we can then do ransac'''
assert s.count(needle)==1;s=s.replace(needle,replacement)
# The right-camera extraction grid must be initialized from the right mask.
assert 'cv::Mat mask1_updated = mask0.clone();' in s
s=s.replace('cv::Mat mask1_updated = mask0.clone();','cv::Mat mask1_updated = mask1.clone();')
f.write_text(s)
