#ifndef ORCA_XMLLOGGER_H
#define ORCA_XMLLOGGER_H

#include <string>
#include <vector>
#include <sstream>
#include <unordered_map>

#include "tinyxml2.h"
#include "logger.h"

using namespace std;
using namespace tinyxml2;

class XMLLogger : public Logger {
	public:
		XMLLogger();

		XMLLogger(std::string fileName, std::string inpFileName);

		XMLLogger(const XMLLogger &obj);

		~XMLLogger() override;

		bool GenerateLog() override;

		void SetSummary(Summary &res) override;

		void
		SetResults(const std::unordered_map<int, std::vector<Point>> &stepsLog,
				   const std::unordered_map<int, std::vector<Point>> &goalsLog,
				   const std::unordered_map<int, std::pair<bool, int>> &resultsLog) override;

		XMLLogger *Clone() const override;

		// 每个 agent 每一步的附加数据（比如优先级、是否继承），在 SetResults 时写成 <step> 的属性。
		// 可以加多组，每组一个属性名。必须在 SetResults 之前调用。
		void AddStepSeries(const std::string &attrName, const std::unordered_map<int, std::vector<float>> &values) {
			stepSeries.emplace_back(attrName, values);
		}

		static std::string GenerateLogFileName(std::string inpFileName, int agentsNum);

	private:
		std::vector<std::pair<std::string, std::unordered_map<int, std::vector<float>>>> stepSeries;

		bool CloneInputFile();

		std::string fileName;
		std::string inpFileName;
		XMLDocument *doc;
		XMLElement *root;
		XMLElement *log;

};


#endif //ORCA_XMLLOGGER_H
