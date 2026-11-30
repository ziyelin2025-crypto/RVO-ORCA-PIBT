#include <iostream>
#include <string>
#include <ostream>
#include <iomanip>
#include <locale>

#include "mission.h"

#define STEP_MAX            1000
#define IS_TIME_BOUNDED     false
#define STOP_BY_SPEED       true
#define TIME_MAX            1000 * 60 * 1


int main(int argc, char *argv[]) {

	// 用法：single_test <task.xml> <agent 数> [最大步数，默认 STEP_MAX]
	if (argc != 3 && argc != 4) {
		std::cout << "Error! Invalid number of arguments.\n";
		std::cout << "Usage: single_test <task.xml> <num_agents> [max_steps]\n";
		return -1;
	}

	string taskfile = string(argv[1]);
	int num = 0;
	try {
		string tmp = string(argv[2]);
		num = stoi(tmp);
		if (num < 1) {
			throw std::invalid_argument("Number of agents must be positive");
		}
	}
	catch (std::invalid_argument) {
		std::cout << "Error! Invalid number of agents." << std::endl;
		return -1;
	}


	unsigned int maxSteps = STEP_MAX;
	if (argc == 4) {
		maxSteps = static_cast<unsigned int>(stoi(string(argv[3])));
	}

	Mission task = Mission(taskfile, num, maxSteps, IS_TIME_BOUNDED, TIME_MAX, STOP_BY_SPEED);
	if (task.ReadTask()) {
		auto summary = task.StartMission();
		auto full_summary = summary.getFullSummary();
		std::vector<std::string> keys, values;
		for(auto it = full_summary.begin(); it != full_summary.end(); ++it) {
			keys.push_back(it->first);
			values.push_back(it->second);
		}

		for (auto &key : keys) {
			std::cout << std::right << std::setfill(' ') << std::setw(15) << key  << ' ';
		}
		std::cout << std::endl;
		for (auto &value : values) {
			std::cout << std::right << std::setfill(' ') << std::setw(15) << value  << ' ';
		}
		std::cout << std::endl;

#if FULL_LOG
		task.SaveLog();
#endif

	}
	else {
		std::cout << "Error during task execution\n";
		return -1;
	}

	return 0;
}
