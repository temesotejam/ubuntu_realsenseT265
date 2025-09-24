// multi_t265_pose_fixed.c
// Build:  gcc -O2 -Wall multi_t265_pose_fixed.c -lrealsense2 -o multi_t265_pose_fixed
// Run  :  ./multi_t265_pose_fixed

#include <librealsense2/rs.h>
#include <librealsense2/h/rs_pipeline.h>
#include <librealsense2/h/rs_frame.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>

static volatile int g_running = 1;
static void on_sigint(int s){ (void)s; g_running = 0; }

static void check(rs2_error* e){
    if(e){
        fprintf(stderr, "RS2 ERROR %s(%s): %s\n",
            rs2_get_failed_function(e),
            rs2_get_failed_args(e),
            rs2_get_error_message(e));
        exit(1);
    }
}

typedef struct {
    char serial[64];
    rs2_pipeline* pipe;
    rs2_config*   cfg;
    rs2_pipeline_profile* prof;
    int active;
} dev_ctx;

int main(void){
    signal(SIGINT, on_sigint);

    rs2_error* e = 0;
    rs2_context* ctx = rs2_create_context(RS2_API_VERSION, &e); check(e);

    // ---- 1) 接続デバイス列挙（シリアル収集のみ） ----
    rs2_device_list* list = rs2_query_devices(ctx, &e); check(e);
    int dev_count = rs2_get_device_count(list, &e); check(e);
    if(dev_count <= 0){
        fprintf(stderr, "No RealSense devices found.\n");
        rs2_delete_device_list(list);
        rs2_delete_context(ctx);
        return 1;
    }

    // 最大dev_count分のシリアル配列（T265のみを入れる）
    char (**serials) = (char**)calloc(dev_count, sizeof(char*));
    if(!serials){ perror("calloc"); exit(1); }
    int t265_count = 0;

    for(int i=0; i<dev_count; ++i){
        rs2_device* dev = rs2_create_device(list, i, &e);
        if(e){ rs2_free_error(e); e = 0; continue; }

        const char* pline = rs2_get_device_info(dev, RS2_CAMERA_INFO_PRODUCT_LINE, &e);
        if(e){ rs2_free_error(e); e = 0; pline = NULL; }

        const char* ser = rs2_get_device_info(dev, RS2_CAMERA_INFO_SERIAL_NUMBER, &e);
        if(e){ rs2_free_error(e); e = 0; ser = NULL; }

        // T265のみ対象（T265は product_line "T200"）
        if(pline && ser && strcmp(pline, "T200")==0){
            serials[t265_count] = (char*)malloc(strlen(ser)+1);
            strcpy(serials[t265_count], ser);
            t265_count++;
        }

        rs2_delete_device(dev); // ここで必ず解放（後でパイプラインが掴む）
    }

    rs2_delete_device_list(list);

    if(t265_count == 0){
        fprintf(stderr, "No T265 (product_line=T200) found.\n");
        rs2_delete_context(ctx);
        free(serials);
        return 2;
    }

    // ---- 2) 少し待ってUSB状態を安定させる（競合・遅延対策）----
    usleep(200*1000); // 200ms

    // ---- 3) 収集したシリアルで各パイプラインを起動 ----
    dev_ctx* devs = (dev_ctx*)calloc(t265_count, sizeof(dev_ctx));
    if(!devs){ perror("calloc devs"); exit(1); }

    int used = 0;
    for(int i=0; i<t265_count; ++i){
        rs2_pipeline* pipe = rs2_create_pipeline(ctx, &e); check(e);
        rs2_config* cfg   = rs2_create_config(&e); check(e);

        rs2_config_enable_device(cfg, serials[i], &e); check(e);
        rs2_config_enable_stream(cfg, RS2_STREAM_POSE, 0, 0, 0, RS2_FORMAT_6DOF, 200, &e); check(e);

        // 起動前に解決してエラーを早期検出
        rs2_pipeline_profile* expect = rs2_config_resolve(cfg, pipe, &e);
        if(e){
            fprintf(stderr, "Config resolve failed for %s: %s\n",
                    serials[i], rs2_get_error_message(e));
            rs2_free_error(e); e = 0;
            rs2_delete_config(cfg);
            rs2_delete_pipeline(pipe);
            continue;
        }
        rs2_delete_pipeline_profile(expect);

        rs2_pipeline_profile* prof = rs2_pipeline_start_with_config(pipe, cfg, &e);
        if(e){
            fprintf(stderr, "Failed to start pipeline for %s: %s\n",
                    serials[i], rs2_get_error_message(e));
            rs2_free_error(e); e = 0;
            rs2_delete_config(cfg);
            rs2_delete_pipeline(pipe);
            continue;
        }

        strncpy(devs[used].serial, serials[i], sizeof(devs[used].serial)-1);
        devs[used].pipe = pipe;
        devs[used].cfg  = cfg;
        devs[used].prof = prof;
        devs[used].active = 1;

        fprintf(stderr, "Started T265 serial=%s\n", devs[used].serial);
        used++;
    }

    // シリアル配列は不要になったので解放
    for(int i=0;i<t265_count;i++) free(serials[i]);
    free(serials);

    if(used == 0){
        fprintf(stderr, "No T265 pipelines started.\n");
        rs2_delete_context(ctx);
        free(devs);
        return 3;
    }

    // ---- メインループ ----
    while(g_running){
        int any = 0;
        for(int i=0; i<used; ++i){
            if(!devs[i].active) continue;

            rs2_frame* frames = NULL;
            int got = rs2_pipeline_poll_for_frames(devs[i].pipe, &frames, &e);
            if(e){
                fprintf(stderr, "poll_for_frames error [%s]: %s\n",
                        devs[i].serial, rs2_get_error_message(e));
                rs2_free_error(e); e = 0;
                continue;
            }
            if(!got) continue;

            any = 1;
            int n = rs2_embedded_frames_count(frames, &e); check(e);
            for(int k=0; k<n; ++k){
                rs2_frame* f = rs2_extract_frame(frames, k, &e); check(e);
                int ext_ok = rs2_is_frame_extendable_to(f, RS2_EXTENSION_POSE_FRAME, &e); check(e);
                if(ext_ok){
                    rs2_pose pose; rs2_pose_frame_get_pose_data(f, &pose, &e); check(e);
                    printf("%s pos=%.3f %.3f %.3f  rot=%.5f %.5f %.5f %.5f  conf(T/M)=%d/%d\n",
                           devs[i].serial,
                           pose.translation.x, pose.translation.y, pose.translation.z,
                           pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w,
                           (int)pose.tracker_confidence, (int)pose.mapper_confidence);
                    fflush(stdout);
                }
                rs2_release_frame(f);
            }
            rs2_release_frame(frames);
        }
        if(!any) usleep(1000);
    }

    // ---- 後始末 ----
    for(int i=0; i<used; ++i){
        if(devs[i].pipe){
            rs2_pipeline_stop(devs[i].pipe, &e);
            if(e){ rs2_free_error(e); e = 0; }
            if(devs[i].prof){ rs2_delete_pipeline_profile(devs[i].prof); }
            if(devs[i].cfg){  rs2_delete_config(devs[i].cfg); }
            rs2_delete_pipeline(devs[i].pipe);
        }
    }
    rs2_delete_context(ctx);
    free(devs);
    fprintf(stderr, "Stopped.\n");
    return 0;
}
