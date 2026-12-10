/***********************************************************************************************************************
 * Copyright (c) 2024 Giri M. Kumar, Mattia Gramuglia, Andrea L'Afflitto. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 *    disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 *    following disclaimer in the documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 *    products derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS “AS IS” AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 **********************************************************************************************************************/

/*
 * File:        check_backstepping_parameters.cpp
 * Author:      ACSL Flight Stack contributors
 * Date:        December 9, 2026
 * For info:    Andrea L'Afflitto, a.lafflitto@vt.edu
 * Description: Offline parameter checks using the controller's startup validator.
 */
#include "BACKSTEPPING_GEOMETRIC_TD_validation.hpp"
#include "quadm.hpp"
#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
    if (argc > 2 || (argc == 2 && std::string(argv[1]) == "--help")) {
        std::cout << "Usage: check_backstepping_parameters [gains.json]\n";
        return argc > 2 ? 2 : 0;
    }
    const std::string path = argc == 2 ? argv[1] :
        "./src/acsl_flight/params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json";
    try {
        std::ifstream input(path);
        if (!input.is_open()) throw std::invalid_argument("Cannot open parameter file: " + path);
        const auto document = nlohmann::json::parse(input);
        const auto report = _quadm_::_backstepping_validation_::validate(
            document, _quadm_::MASS, _quadm_::inertia_matrix_q);
        std::cout << report.text();
        std::cout << (report.cleared() ? "CLEARED" : "BLOCKED")
                  << ": conditional checks for the declared bounds; not a complete flight guarantee.\n";
        return report.cleared() ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << "[FAIL] INPUT.FILE: " << error.what() << "\nBLOCKED\n";
        return 2;
    }
}
