#include "../includes/CSVLogger.h"
#include <iomanip>
CSVLogger::CSVLogger(const std::string& filename):
	file_(filename, std::ios::out | std::ios::trunc)
{
	if (!file_ || !file_.is_open()) {
		throw std::runtime_error(
			"Unable to open CSV file"
		);
	}
	file_ << std::fixed << std::setprecision(12);
}

void CSVLogger::writeHeader()
{
	file_ << "time,u,v,w,p,q,r,phi,theta,psi,pn,pe,pd\n";
}

void CSVLogger::write(const StateVector& vector, double time)
{
	file_ << time;
	for (Eigen::Index i = 0; i < vector.size(); i++)
		file_ << "," << vector(i);	
	file_ << "\n";
}
