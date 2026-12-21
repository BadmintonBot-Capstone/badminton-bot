// capture_calibration_lens.cpp — Save lens shots for each camera's own model (focal length, centre, distortion).
// A copy of capture_calibration.cpp: the same cameras, settings, board and keys, but a shot is saved whenever either
// camera sees at least MIN_LENS corners; the other camera does not need to see the board, so every part of each image
// can be covered, corners and edges included, which pairs cannot reach when the cameras share only part of their view.
// Both cameras are hardware triggered, so their images of one shot show the same board pose. Each shot has one number
// for both cameras: lens_left_NNN.png / lens_right_NNN.png. A camera's image is saved when it sees at least MIN_LENS
// corners, or MIN_OTHER when the other camera qualified (the same board pose seen by both ties the cameras together for
// a joint fit such as mrcal's). A shot with both files is a simultaneous pair. shots.csv lists every shot and its
// corner counts. Numbering continues after any shots already in --output, so a folder can be added to later.
// tools/stereo_calibrate_lens.py fits each lens from these, then the cameras' relative position from the pairs
// capture_calibration saved.
//
// Usage:
//   ./capture_calibration_lens --config config/ [--output data/calibration_lens]
//                              [--exposure us] [--gain db] [--fps n] [--interval s]
//
// Space starts and stops the countdown loop (a shot every --interval seconds, default 3),
// 's' saves right away, 'f' toggles fullscreen, 'q' quits. Saved corners stay drawn in each view, so the gaps show.

#include "core/camera.hpp"
#include "core/config.hpp"
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>

namespace {

constexpr int MIN_LENS = 12;    // corners one camera must see for its shot to be saved
constexpr int MIN_OTHER = 6;    // corners the other camera must see for its image of the same shot to be saved too

cv::aruco::CharucoBoard load_board(const std::string& path)
{
    static const std::map<std::string, cv::aruco::PredefinedDictionaryType> dicts = {
        {"DICT_4X4_50", cv::aruco::DICT_4X4_50},   {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
        {"DICT_5X5_50", cv::aruco::DICT_5X5_50},   {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
        {"DICT_6X6_50", cv::aruco::DICT_6X6_50},   {"DICT_6X6_250", cv::aruco::DICT_6X6_250},
    };
    YAML::Node n = YAML::LoadFile(path);
    auto dict = cv::aruco::getPredefinedDictionary(dicts.at(n["dictionary"].as<std::string>()));
    return cv::aruco::CharucoBoard({n["squares_x"].as<int>(), n["squares_y"].as<int>()},
                                   n["square_mm"].as<float>() / 1000, n["marker_mm"].as<float>() / 1000, dict);
}

// detects on a half size copy for speed, corners come back in full resolution pixels
void detect(const cv::aruco::CharucoDetector& det, const cv::Mat& bgr, std::vector<cv::Point2f>& corners,
            std::vector<int>& ids)
{
    cv::Mat grey, half;
    cv::cvtColor(bgr, grey, cv::COLOR_BGR2GRAY);
    cv::resize(grey, half, {}, 0.5, 0.5, cv::INTER_AREA);
    corners.clear();
    ids.clear();
    det.detectBoard(half, corners, ids);
    for (auto& c : corners) c *= 2.0f;
}

int run(int argc, char** argv);

} // namespace

// an uncaught exception ends a Windows release build silently, so say what went wrong
int main(int argc, char** argv)
{
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[calibration] error: %s\n", e.what());
        return 1;
    }
}

namespace {

int run(int argc, char** argv)
{
    std::string config_dir = "config";
    std::string output_dir = "data/calibration_lens";
    // calibration only needs still, clear shots, so these default brighter and slower than camera.yaml
    double exposure = 8333, gain = 12, interval = 3;
    int fps = 20;

    for (int i = 1; i < argc; ++i) {
        auto is = [&](const char* flag) { return !std::strcmp(argv[i], flag) && i + 1 < argc; };
        if      (is("--config"))   config_dir = argv[++i];
        else if (is("--output"))   output_dir = argv[++i];
        else if (is("--exposure")) exposure   = std::atof(argv[++i]);
        else if (is("--gain"))     gain       = std::atof(argv[++i]);
        else if (is("--fps"))      fps        = std::atoi(argv[++i]);
        else if (is("--interval")) interval   = std::atof(argv[++i]);
    }

    std::filesystem::create_directories(output_dir);

    // the folder keeps a copy of the board it was captured with, stereo_calibrate.py reads it from there
    const std::string board_path = config_dir + "/board.yaml";
    std::filesystem::copy_file(board_path, output_dir + "/board.yaml",
                               std::filesystem::copy_options::overwrite_existing);
    auto board = load_board(board_path);
    cv::aruco::CharucoDetector detector(board);

    auto cfg = baddy::load_config(config_dir);
    cfg.camera.exposure_us = exposure;
    cfg.camera.gain_db     = gain;
    cfg.camera.fps         = fps;
    baddy::StereoCamera camera(cfg.camera);
    camera.start();

    std::printf("[calibration] lens shots, each camera on its own, saving to %s/  exposure %.0f us  gain %.1f dB  %d fps\n",
                output_dir.c_str(), exposure, gain, fps);
    std::puts("Space starts/stops the countdown, 's' saves now, 'f' fullscreen, 'q' quits.");

    const char* win = "Calibration Capture";
    cv::namedWindow(win, cv::WINDOW_NORMAL);
    cv::resizeWindow(win, 1920, 600);

    using clock = std::chrono::steady_clock;
    cv::Mat left, right;
    int64_t ts_ns = 0;
    int frames = 0;
    int lens_count[2] = {0, 0}, both_count = 0;
    // continue the numbering after any shots already in the folder, never overwrite them
    int shot = 0;
    for (const auto& e : std::filesystem::directory_iterator(output_dir)) {
        std::string n = e.path().filename().string();
        int k = -1;
        if (std::sscanf(n.c_str(), "lens_left_%d.png", &k) == 1 || std::sscanf(n.c_str(), "lens_right_%d.png", &k) == 1)
            shot = std::max(shot, k + 1);
    }
    if (shot) std::printf("[calibration] %s already has shots, numbering from %d\n", output_dir.c_str(), shot);
    const std::string csv_path = output_dir + "/shots.csv";
    bool new_csv = !std::filesystem::exists(csv_path);
    FILE* csv = std::fopen(csv_path.c_str(), "a");
    if (!csv) throw std::runtime_error("cannot write " + csv_path);
    if (new_csv) std::fprintf(csv, "shot,corners_left,corners_right,saved_left,saved_right\n");
    std::vector<cv::Point2f> saved_left, saved_right;   // every corner saved so far, to show which parts are covered
    auto t0 = clock::now();
    bool looping = false, fullscreen = false;
    auto next_shot = clock::now();
    auto flash_until = clock::now();
    std::string flash_text;
    cv::Scalar flash_col;

    while (true) {
        if (!camera.grab(left, right, ts_ns))
            continue;
        ++frames;

        std::vector<cv::Point2f> cl, cr;
        std::vector<int> il, ir;
        detect(detector, left, cl, il);
        detect(detector, right, cr, ir);

        auto now = clock::now();
        auto try_save = [&]() {
            std::string saved;
            const cv::Mat* imgs[2] = {&left, &right};
            const std::vector<cv::Point2f>* cs[2] = {&cl, &cr};
            std::vector<cv::Point2f>* keep[2] = {&saved_left, &saved_right};
            const char* side[2] = {"left", "right"};
            bool any = cs[0]->size() >= MIN_LENS || cs[1]->size() >= MIN_LENS;
            bool save[2] = {false, false};
            for (int k = 0; k < 2; ++k)
                save[k] = any && cs[k]->size() >= size_t(cs[k]->size() >= MIN_LENS ? MIN_LENS : MIN_OTHER);
            for (int k = 0; k < 2; ++k) {
                if (!save[k]) continue;
                char path[256];
                std::snprintf(path, sizeof(path), "%s/lens_%s_%03d.png", output_dir.c_str(), side[k], shot);
                cv::imwrite(path, *imgs[k]);
                keep[k]->insert(keep[k]->end(), cs[k]->begin(), cs[k]->end());
                ++lens_count[k];
                saved += std::string(saved.empty() ? "" : " ") + (k ? "R" : "L");
            }
            if (any) {
                std::fprintf(csv, "%d,%zu,%zu,%d,%d\n", shot, cl.size(), cr.size(), int(save[0]), int(save[1]));
                std::fflush(csv);
                if (save[0] && save[1]) { ++both_count; saved += " (both)"; }
                saved = "#" + std::to_string(shot) + " " + saved;
                ++shot;
            }
            if (saved.empty()) {
                std::printf("  Not saved: corners L %zu  R %zu (need %d in one camera)\n", cl.size(), cr.size(), MIN_LENS);
                flash_text = "NOT SEEN";
                flash_col  = {0, 0, 255};
            } else {
                std::printf("  Saved %s (corners L %zu  R %zu)\n", saved.c_str(), cl.size(), cr.size());
                flash_text = "SAVED " + saved;
                flash_col  = {0, 255, 0};
            }
            std::fflush(stdout);
            flash_until = now + std::chrono::milliseconds(800);
        };
        if (looping && now >= next_shot) {
            try_save();
            next_shot = now + std::chrono::milliseconds(int(interval * 1000));
        }

        cv::Mat disp_l, disp_r, combined;
        cv::resize(left, disp_l, {960, 600});
        cv::resize(right, disp_r, {960, 600});
        const float s = 960.0f / left.cols;
        for (auto& c : saved_left) cv::circle(disp_l, c * s, 3, {255, 128, 0}, cv::FILLED);
        for (auto& c : saved_right) cv::circle(disp_r, c * s, 3, {255, 128, 0}, cv::FILLED);
        for (auto& c : cl) cv::circle(disp_l, c * s, 6, {0, 255, 0}, 2);
        for (auto& c : cr) cv::circle(disp_r, c * s, 6, {0, 255, 0}, 2);
        cv::hconcat(disp_l, disp_r, combined);

        double secs = std::chrono::duration<double>(now - t0).count();
        char label[200];
        std::snprintf(label, sizeof(label), "Saved: L %d  R %d  both %d   corners L %zu  R %zu   %.1f fps   %s",
                      lens_count[0], lens_count[1], both_count, il.size(), ir.size(), frames / std::max(secs, 1e-3),
                      looping ? "space stops" : "space starts the countdown");
        bool ready = il.size() >= MIN_LENS || ir.size() >= MIN_LENS;
        cv::Scalar col = ready ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
        cv::putText(combined, label, {14, 40}, cv::FONT_HERSHEY_SIMPLEX, 1.0, {0, 0, 0}, 6);
        cv::putText(combined, label, {14, 40}, cv::FONT_HERSHEY_SIMPLEX, 1.0, col, 2);

        // big enough to read from where the board is held
        auto big = [&](const std::string& text, cv::Scalar c) {
            int base = 0;
            cv::Size sz = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 9, 24, &base);
            cv::Point org((combined.cols - sz.width) / 2, (combined.rows + sz.height) / 2);
            cv::putText(combined, text, org, cv::FONT_HERSHEY_SIMPLEX, 9, {0, 0, 0}, 40);
            cv::putText(combined, text, org, cv::FONT_HERSHEY_SIMPLEX, 9, c, 24);
        };
        if (now < flash_until) {
            big(flash_text, flash_col);
        } else if (looping) {
            double left_s = std::chrono::duration<double>(next_shot - now).count();
            big(std::to_string(int(std::ceil(std::max(left_s, 0.0)))), col);
        }

        cv::imshow(win, combined);

        int key = cv::waitKey(1) & 0xFF;
        if (key == 'q') break;
        if (key == 's') try_save();
        if (key == ' ') {
            looping = !looping;
            next_shot = now + std::chrono::milliseconds(int(interval * 1000));
        }
        if (key == 'f') {
            fullscreen = !fullscreen;
            cv::setWindowProperty(win, cv::WND_PROP_FULLSCREEN, fullscreen ? cv::WINDOW_FULLSCREEN : cv::WINDOW_NORMAL);
        }
    }

    camera.stop();
    cv::destroyAllWindows();
    std::fclose(csv);
    std::printf("[calibration] done. Images saved this run: left %d, right %d, both cameras in %d shots.\n",
                lens_count[0], lens_count[1], both_count);
    return 0;
}

} // namespace
