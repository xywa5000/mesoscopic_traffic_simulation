#include <iostream>

int main(int argc, char* argv[]) {
    std::cout << "=== Mesoscopic Traffic Simulation Engine ===" << std::endl;
    std::cout << "Version: 0.1.0 (C++20)" << std::endl;

    if (argc > 1) {
        std::cout << "Loading scenario/configuration from: " << argv[1] << std::endl;
    } else {
        std::cout << "No configuration provided. Usage: meso_sim <config_file.yaml|json>" << std::endl;
    }

    return 0;
}
