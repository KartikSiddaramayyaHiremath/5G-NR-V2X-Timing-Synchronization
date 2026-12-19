#include <iostream>
#include <fstream>
#include <cstdint>
#include <cmath>
#include <cstdlib>
#include <string>

#define RX_COMPLEX       28551
#define TEMPLATE_COMPLEX 4384

#define RX_SCALARS       (RX_COMPLEX * 2)
#define TEMPLATE_SCALARS (TEMPLATE_COMPLEX * 2)

// Must match cpp_sync.cpp top-level function signature exactly.
void cpp_sync(
    const int16_t rx_iq[RX_SCALARS],
    const int16_t template0_iq[TEMPLATE_SCALARS],
    const int16_t template1_iq[TEMPLATE_SCALARS],
    int *timing_sample,
    int *cfo_hz,
    int *n_id2,
    int *adaptive_top_k,
    int *status
);

int main() {
    static int16_t rx[RX_SCALARS];
    static int16_t template0[TEMPLATE_SCALARS];
    static int16_t template1[TEMPLATE_SCALARS];

    // --------------------------------------------------------
    // Open the generated Python vector files.
    // --------------------------------------------------------
    // Try the run directory first, then the original project folder.
    const char *search_dirs[] = {
        "",
        "C:/Users/HP/Downloads/vitis_workspace/CPP_ADAPTIVE_HLS/CPP_ADAPTIVE_HLS/",
        "../../../../",
        "../../../../../"
    };

    auto open_vec = [&](std::ifstream &f, const char *name) {
        for (const char *d : search_dirs) {
            f.clear();
            f.open(std::string(d) + name);
            if (f.is_open()) {
                std::cout << "Opened " << d << name << std::endl;
                return;
            }
        }
    };

    std::ifstream rx_file, t0_file, t1_file;
    open_vec(rx_file, "rx_iq16.txt");
    open_vec(t0_file, "template0_iq16.txt");
    open_vec(t1_file, "template1_iq16.txt");

    if (!rx_file.is_open() ||
        !t0_file.is_open() ||
        !t1_file.is_open()) {

        std::cerr << "ERROR: Cannot open vector files." << std::endl;
        std::cerr << "Add rx_iq16.txt, template0_iq16.txt, template1_iq16.txt as testbench files." << std::endl;
        return 1;
    }

    // --------------------------------------------------------
    // Read received signal.
    // --------------------------------------------------------
    for (int i = 0; i < RX_SCALARS; ++i) {
        if (!(rx_file >> rx[i])) {
            std::cerr << "ERROR reading RX sample " << i << std::endl;
            return 1;
        }
    }

    // --------------------------------------------------------
    // Read N_ID2 = 0 template.
    // --------------------------------------------------------
    for (int i = 0; i < TEMPLATE_SCALARS; ++i) {
        if (!(t0_file >> template0[i])) {
            std::cerr << "ERROR reading template0 sample "
                      << i << std::endl;
            return 1;
        }
    }

    // --------------------------------------------------------
    // Read N_ID2 = 1 template.
    // --------------------------------------------------------
    for (int i = 0; i < TEMPLATE_SCALARS; ++i) {
        if (!(t1_file >> template1[i])) {
            std::cerr << "ERROR reading template1 sample "
                      << i << std::endl;
            return 1;
        }
    }

    rx_file.close();
    t0_file.close();
    t1_file.close();

    std::cout << "All input vectors loaded successfully." << std::endl;
    std::cout << "RX complex samples: " << RX_COMPLEX << std::endl;
    std::cout << "Template complex samples: " << TEMPLATE_COMPLEX << std::endl;

    // --------------------------------------------------------
    // Run HLS function.
    // --------------------------------------------------------
    int timing = -1;
    int cfo = 0;
    int nid2 = -1;
    int top_k = 0;
    int status = 0;

    std::cout << "\nRunning fixed-point HLS algorithm (4 ns target)..." << std::endl;

    cpp_sync(
        rx,
        template0,
        template1,
        &timing,
        &cfo,
        &nid2,
        &top_k,
        &status
    );

    // --------------------------------------------------------
    // Print estimated results.
    // --------------------------------------------------------
    std::cout << "\n====================================" << std::endl;
    std::cout << " HLS SIMULATION RESULTS" << std::endl;
    std::cout << "====================================" << std::endl;

    std::cout << "Status          : " << status << std::endl;
    std::cout << "Timing sample   : " << timing << std::endl;
    std::cout << "CFO (Hz)        : " << cfo << std::endl;
    std::cout << "N_ID2           : " << nid2 << std::endl;
    std::cout << "Adaptive Top-K  : " << top_k << std::endl;

    // --------------------------------------------------------
    // Reference values from the existing project capture.
    // --------------------------------------------------------
    const int reference_timing = 2231;
    const float reference_cfo = -26991.5729f;
    const int reference_nid2 = 1;

    std::cout << "\n====================================" << std::endl;
    std::cout << " REFERENCE COMPARISON" << std::endl;
    std::cout << "====================================" << std::endl;

    std::cout << "Reference timing : " << reference_timing << std::endl;
    std::cout << "Timing error     : " << timing - reference_timing << " samples" << std::endl;
    std::cout << "Reference CFO    : " << reference_cfo << " Hz" << std::endl;
    std::cout << "CFO error        : " << cfo - reference_cfo << " Hz" << std::endl;
    std::cout << "Reference N_ID2  : " << reference_nid2 << std::endl;

    // --------------------------------------------------------
    // Basic pass/fail checks.
    // --------------------------------------------------------
    bool pass = true;

    if (status != 1) {
        std::cout << "FAIL: HLS algorithm did not return success." << std::endl;
        pass = false;
    }

    if (timing < 2208 || timing > 2208 + 64) {
        std::cout << "FAIL: Timing outside search window." << std::endl;
        pass = false;
    }

    if (nid2 != 0 && nid2 != 1) {
        std::cout << "FAIL: Invalid N_ID2." << std::endl;
        pass = false;
    }

    if (top_k != 1 && top_k != 2 && top_k != 4) {
        std::cout << "FAIL: Invalid adaptive Top-K." << std::endl;
        pass = false;
    }

    // Reference checks against the project capture.
    // CFO is reported on a 2500 Hz grid, so +/-2500 Hz is the tolerance.
    if (nid2 != reference_nid2) {
        std::cout << "FAIL: N_ID2 differs from reference." << std::endl;
        pass = false;
    }
    if (std::abs(timing - reference_timing) > 1) {
        std::cout << "FAIL: Timing differs from reference by more than 1 sample." << std::endl;
        pass = false;
    }
    if (std::fabs(cfo - reference_cfo) > 2500.0f) {
        std::cout << "FAIL: CFO differs from reference by more than 2500 Hz." << std::endl;
        pass = false;
    }

    if (pass) {
        std::cout << "\nOUTPUT AND REFERENCE CHECKS PASSED SUCCESSFULLY." << std::endl;
        return 0;
    } else {
        std::cout << "\nCHECKS FAILED." << std::endl;
        return 1;
    }
}