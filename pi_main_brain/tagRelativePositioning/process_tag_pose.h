#ifndef PROCESS_TAG_POSE_H
#define PROCESS_TAG_POSE_H

#include <apriltag/apriltag.h>
#include <apriltag/apriltag_pose.h>

// Estimate the tag pose and print the camera position relative to the tag.
void process_tag_pose(apriltag_detection_t *det, apriltag_pose_t *pose);

#endif
