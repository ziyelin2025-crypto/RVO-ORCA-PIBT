#ifndef ORCA_MISSION_H
#define ORCA_MISSION_H

#include <iostream>
#include <vector>
#include <string>
#include <cmath>
#include <fstream>
#include <unordered_map>
#include <chrono>

#include "agent.h"
#include "summary.h"
#include "xml_reader.h"
#include "xml_logger.h"
#include "mapf_instances_logger.h"
#include "pibt_rvo_planner.h"

using namespace tinyxml2;

class Mission {
	public:
		Mission() = delete;

		Mission(std::string fileName, unsigned int agentsNum, unsigned int stepsTh, bool time, size_t timeTh,
				bool speedStop);

		Mission(const Mission &obj);

		~Mission();

		bool ReadTask();

		Summary StartMission();

		Mission &operator=(const Mission &obj);

#if FULL_LOG

		bool SaveLog();

#endif

	private:
		void UpdateSate();

		void AssignNeighbours();

		bool IsFinished();

		vector<Agent *> agents;
		Reader *taskReader;
		Map *map;
		environment_options *options;
		Summary missionResult;
		std::unordered_map<int, std::pair<bool, int>> resultsLog;
		MAPFInstancesLogger MAPFLog;

		bool isTimeBounded;
		bool stopByMeanSpeed;
		bool allStops;
		size_t timeTreshhold;

		unsigned int stepsCount;
		unsigned int stepsTreshhold;
		unsigned int agentsNum;
		unsigned int collisionsCount;
		unsigned int collisionsObstCount;
		std::vector<std::list<float>> commonSpeedsBuffer;


#if FULL_LOG
		Logger *taskLogger;
		std::unordered_map<int, std::vector<Point>> stepsLog;
		std::unordered_map<int, std::vector<Point>> goalsLog;
		// PIBT-RVO 每一步的附加日志：属性名 -> (agent id -> 每一步的值)
		std::unordered_map<std::string, std::unordered_map<int, std::vector<float>>> pibtLog;
#endif
};


#endif //ORCA_MISSION_H
