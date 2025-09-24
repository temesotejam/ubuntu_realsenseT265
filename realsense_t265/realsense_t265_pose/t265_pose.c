#include <librealsense2/rs.h>
#include <librealsense2/h/rs_pipeline.h>
#include <librealsense2/h/rs_frame.h>
#include <stdio.h>
#include <stdlib.h>
static void check(rs2_error* e){ if(e){fprintf(stderr,"%s(%s): %s\n",
  rs2_get_failed_function(e), rs2_get_failed_args(e), rs2_get_error_message(e)); exit(1);} }

int main(void){
  rs2_error* e = 0;
  rs2_context* ctx = rs2_create_context(RS2_API_VERSION, &e); check(e);

  rs2_pipeline* pipe = rs2_create_pipeline(ctx, &e); check(e);
  rs2_config* cfg = rs2_create_config(&e); check(e);

  // 必須：T265のPOSEストリームを明示（解像度/ fps はダミー可）
  rs2_config_enable_stream(cfg, RS2_STREAM_POSE, 0, 0, 0, RS2_FORMAT_6DOF, 200, &e); check(e);
  rs2_pipeline_profile* prof = rs2_pipeline_start_with_config(pipe, cfg, &e); check(e);
  (void)prof;

  while(1){
    rs2_frame* frames = rs2_pipeline_wait_for_frames(pipe, RS2_DEFAULT_TIMEOUT, &e); check(e);
    int n = rs2_embedded_frames_count(frames, &e); check(e);
    for(int i=0;i<n;i++){
      rs2_frame* f = rs2_extract_frame(frames, i, &e); check(e);
      if (rs2_is_frame_extendable_to(f, RS2_EXTENSION_POSE_FRAME, &e)) { // ← ここが重要
        rs2_pose pose; rs2_pose_frame_get_pose_data(f, &pose, &e); check(e);
        printf("pos = %.3f %.3f %.3f  conf=%d\n",
               pose.translation.x, pose.translation.y, pose.translation.z,
               (int)pose.tracker_confidence);
      }
      rs2_release_frame(f);
    }
    rs2_release_frame(frames);
  }
  return 0;
}
