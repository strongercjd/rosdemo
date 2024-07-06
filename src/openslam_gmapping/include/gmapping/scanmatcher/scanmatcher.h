#ifndef SCANMATCHER_H
#define SCANMATCHER_H

#include "gmapping/scanmatcher/icp.h"
#include "gmapping/scanmatcher/smmap.h"
#include <gmapping/utils/macro_params.h>
#include <gmapping/utils/stat.h>
#include <iostream>
#include <gmapping/utils/gvalues.h>
#include <gmapping/scanmatcher/scanmatcher_export.h>
#define LASER_MAXBEAMS 2048

namespace GMapping
{

	class SCANMATCHER_EXPORT ScanMatcher
	{
	public:
		typedef Covariance3 CovarianceMatrix;

		ScanMatcher();
		~ScanMatcher();
		double icpOptimize(OrientedPoint &pnew, const ScanMatcherMap &map, const OrientedPoint &p, const double *readings) const;
		double optimize(OrientedPoint &pnew, const ScanMatcherMap &map, const OrientedPoint &p, const double *readings) const;
		double optimize(OrientedPoint &mean, CovarianceMatrix &cov, const ScanMatcherMap &map, const OrientedPoint &p, const double *readings) const;

		double registerScan(ScanMatcherMap &map, const OrientedPoint &p, const double *readings);
		void setLaserParameters(unsigned int beams, double *angles, const OrientedPoint &lpose);
		void setMatchingParameters(double urange, double range, double sigma, int kernsize, double lopt, double aopt, int iterations, double likelihoodSigma = 1, unsigned int likelihoodSkip = 0);
		void invalidateActiveArea();
		void computeActiveArea(ScanMatcherMap &map, const OrientedPoint &p, const double *readings);

		inline double icpStep(OrientedPoint &pret, const ScanMatcherMap &map, const OrientedPoint &p, const double *readings) const;
		inline double score(const ScanMatcherMap &map, const OrientedPoint &p, const double *readings) const;
		inline unsigned int likelihoodAndScore(double &s, double &l, const ScanMatcherMap &map, const OrientedPoint &p, const double *readings) const;
		double likelihood(double &lmax, OrientedPoint &mean, CovarianceMatrix &cov, const ScanMatcherMap &map, const OrientedPoint &p, const double *readings);
		double likelihood(double &_lmax, OrientedPoint &_mean, CovarianceMatrix &_cov, const ScanMatcherMap &map, const OrientedPoint &p, Gaussian3 &odometry, const double *readings, double gain = 180.);
		inline const double *laserAngles() const { return m_laserAngles; }
		inline unsigned int laserBeams() const { return m_laserBeams; }

		static const double nullLikelihood;

	protected:
		// state of the matcher
		bool m_activeAreaComputed;

		/**laser parameters*/
		unsigned int m_laserBeams;
		double m_laserAngles[LASER_MAXBEAMS];
		// OrientedPoint m_laserPose;
		PARAM_SET_GET(OrientedPoint, laserPose, protected, public, public)
		PARAM_SET_GET(double, laserMaxRange, protected, public, public)
		/**scan_matcher parameters*/
		PARAM_SET_GET(double, usableRange, protected, public, public)
		PARAM_SET_GET(double, gaussianSigma, protected, public, public)
		PARAM_SET_GET(double, likelihoodSigma, protected, public, public)
		PARAM_SET_GET(int, kernelSize, protected, public, public)
		PARAM_SET_GET(double, optAngularDelta, protected, public, public)
		PARAM_SET_GET(double, optLinearDelta, protected, public, public)
		PARAM_SET_GET(unsigned int, optRecursiveIterations, protected, public, public)
		PARAM_SET_GET(unsigned int, likelihoodSkip, protected, public, public)
		PARAM_SET_GET(double, llsamplerange, protected, public, public)
		PARAM_SET_GET(double, llsamplestep, protected, public, public)
		PARAM_SET_GET(double, lasamplerange, protected, public, public)
		PARAM_SET_GET(double, lasamplestep, protected, public, public)
		PARAM_SET_GET(bool, generateMap, protected, public, public)
		PARAM_SET_GET(double, enlargeStep, protected, public, public)
		PARAM_SET_GET(double, fullnessThreshold, protected, public, public)
		PARAM_SET_GET(double, angularOdometryReliability, protected, public, public)
		PARAM_SET_GET(double, linearOdometryReliability, protected, public, public)
		PARAM_SET_GET(double, freeCellRatio, protected, public, public)
		PARAM_SET_GET(unsigned int, initialBeamsSkip, protected, public, public)

		// allocate this large array only once
		IntPoint *m_linePoints;
	};

	inline double ScanMatcher::icpStep(OrientedPoint &pret, const ScanMatcherMap &map, const OrientedPoint &p, const double *readings) const
	{
		const double *angle = m_laserAngles + m_initialBeamsSkip;
		OrientedPoint lp = p;
		lp.x += cos(p.theta) * m_laserPose.x - sin(p.theta) * m_laserPose.y;
		lp.y += sin(p.theta) * m_laserPose.x + cos(p.theta) * m_laserPose.y;
		lp.theta += m_laserPose.theta;
		unsigned int skip = 0;
		double freeDelta = map.getDelta() * m_freeCellRatio;
		std::list<PointPair> pairs;

		for (const double *r = readings + m_initialBeamsSkip; r < readings + m_laserBeams; r++, angle++)
		{
			skip++;
			skip = skip > m_likelihoodSkip ? 0 : skip;
			if (*r > m_usableRange || *r == 0.0)
				continue;
			if (skip)
				continue;
			Point phit = lp;
			phit.x += *r * cos(lp.theta + *angle);
			phit.y += *r * sin(lp.theta + *angle);
			IntPoint iphit = map.world2map(phit);
			Point pfree = lp;
			pfree.x += (*r - map.getDelta() * freeDelta) * cos(lp.theta + *angle);
			pfree.y += (*r - map.getDelta() * freeDelta) * sin(lp.theta + *angle);
			pfree = pfree - phit;
			IntPoint ipfree = map.world2map(pfree);
			bool found = false;
			Point bestMu(0., 0.);
			Point bestCell(0., 0.);
			for (int xx = -m_kernelSize; xx <= m_kernelSize; xx++)
				for (int yy = -m_kernelSize; yy <= m_kernelSize; yy++)
				{
					IntPoint pr = iphit + IntPoint(xx, yy);
					IntPoint pf = pr + ipfree;
					// AccessibilityState s=map.storage().cellState(pr);
					// if (s&Inside && s&Allocated){
					const PointAccumulator &cell = map.cell(pr);
					const PointAccumulator &fcell = map.cell(pf);
					if (((double)cell) > m_fullnessThreshold && ((double)fcell) < m_fullnessThreshold)
					{
						Point mu = phit - cell.mean();
						if (!found)
						{
							bestMu = mu;
							bestCell = cell.mean();
							found = true;
						}
						else if ((mu * mu) < (bestMu * bestMu))
						{
							bestMu = mu;
							bestCell = cell.mean();
						}
					}
					//}
				}
			if (found)
			{
				pairs.push_back(std::make_pair(phit, bestCell));
				// std::cerr << "(" << phit.x-bestCell.x << "," << phit.y-bestCell.y << ") ";
			}
			// std::cerr << std::endl;
		}

		OrientedPoint result(0, 0, 0);
		// double icpError=icpNonlinearStep(result,pairs);
		std::cerr << "result(" << pairs.size() << ")=" << result.x << " " << result.y << " " << result.theta << std::endl;
		pret.x = p.x + result.x;
		pret.y = p.y + result.y;
		pret.theta = p.theta + result.theta;
		pret.theta = atan2(sin(pret.theta), cos(pret.theta));
		return score(map, p, readings);
	}
	/*
	(1) 将lidar数据转换到世界坐标系下；
	(2) 计算每条激光线击中的点的坐标phit、前一个空闲点free以及各自对应的cell坐标；
	(3) 若cell(phit)>占据阈值且cell(free)<占据阈值转到(4)，否则转到(1)；
	(4) Mu为击中点坐标与cell坐标均值的差值，并标记为找到；
	(5) 计算所有光线的score和。
	*/
	inline double ScanMatcher::score(const ScanMatcherMap &map, const OrientedPoint &p, const double *readings) const
	{
		double s = 0;
		const double *angle = m_laserAngles + m_initialBeamsSkip; // 应该是点云的角度
		OrientedPoint lp = p;									  // 获取机器人位姿
		// 先获取雷达在世界的坐标系
		lp.x += cos(p.theta) * m_laserPose.x - sin(p.theta) * m_laserPose.y; // 获取坐标
		lp.y += sin(p.theta) * m_laserPose.x + cos(p.theta) * m_laserPose.y;
		// 根据雷达坐标将点云变换到世界坐标系
		lp.theta += m_laserPose.theta;
		unsigned int skip = 0;
		/*
		 * map.getDelta表示地图分辨率 m_freeCellRatio = sqrt(2)
		 * 意思是如果激光hit了某个点 那么沿着激光方向的freeDelta距离的地方要是空闲才可以
		 */
		double freeDelta = map.getDelta() * m_freeCellRatio; // free 空间分辨率
		// 枚举所有激光束,r为激光束的长度
		for (const double *r = readings + m_initialBeamsSkip; r < readings + m_laserBeams; r++, angle++)
		{
			skip++;
			// 设定跳过激光束
			skip = skip > m_likelihoodSkip ? 0 : skip; // 达到似然域跳过数量,就重置skip
			if (skip || *r > m_usableRange || *r == 0.0)
				continue;
			Point phit = lp;
			// 计算出hit的点在世界的坐标
			phit.x += *r * cos(lp.theta + *angle); // 激光击中点坐标
			phit.y += *r * sin(lp.theta + *angle);
			// 激光点世界坐标转到地图坐标
			IntPoint iphit = map.world2map(phit);								   // 坐标转换
			Point pfree = lp;													   // 激光束方向的空闲终点
			pfree.x += (*r - map.getDelta() * freeDelta) * cos(lp.theta + *angle); // 将雷达坐标加上hit前的空闲激光束坐标（相对激光雷达坐标）=空闲点的世界坐标
			pfree.y += (*r - map.getDelta() * freeDelta) * sin(lp.theta + *angle);
			pfree = pfree - phit;					// 空闲点终点到激光hit点的向量
			IntPoint ipfree = map.world2map(pfree); // 网格与障碍物之间差值，转成地图坐标
			bool found = false;
			Point bestMu(0., 0.);
			/*在kernelSize大小的窗口中搜索出最优最可能被这个激光束击中的点 这个kernelSize在大小为1*/
			// m_kernelSize对应概率机器人p130的第七行m
			for (int xx = -m_kernelSize; xx <= m_kernelSize; xx++)
				for (int yy = -m_kernelSize; yy <= m_kernelSize; yy++)
				{
					IntPoint pr = iphit + IntPoint(xx, yy);
					IntPoint pf = pr + ipfree;
					// AccessibilityState s=map.storage().cellState(pr);
					// if (s&Inside && s&Allocated){
					// 根据坐标对应栅格,//PointAccumulator将击中的点位置叠加,并且求均值
					const PointAccumulator &cell = map.cell(pr);  // 记录击中的坐标值
					const PointAccumulator &fcell = map.cell(pf); // 记录空闲坐标值
					if (((double)cell) > m_fullnessThreshold && ((double)fcell) < m_fullnessThreshold)
					{								   // 判断点是否符合条件
						Point mu = phit - cell.mean(); // mean 1./n*Point(acc.x, acc.y)其中cell的坐标计算如下，n为被击中的次数，acc.x和acc.y是击中的累加值：
						if (!found)
						{ // 第一次时候将bestMu=mu
							bestMu = mu;
							found = true;
						}
						else
							bestMu = (mu * mu) < (bestMu * bestMu) ? mu : bestMu; // 保存最小Mu，选取距离最短的
					}
					//}
				}
			if (found) // 计算雷达地图匹配的 score，//高斯分布获取得分,对概率机器人p130的prob(dist,6hit)
				s += exp(-1. / m_gaussianSigma * bestMu * bestMu);
		}
		return s;
	}
	/*
	(1) 计算原理和score函数是一样的，只不过函数里的位姿是匹配成功的最优位姿或者是（匹配不成功时）的里程计位姿；
	(2) 除了该粒子的得分外，还计算了该粒子的所有似然值的和，这个似然和是把没有击中障碍物的激光束也算进去了，这个似然和用来表示该粒子的权重。
	*/
	inline unsigned int ScanMatcher::likelihoodAndScore(double &s, double &l, const ScanMatcherMap &map, const OrientedPoint &p, const double *readings) const
	{
		using namespace std;
		l = 0; // 似然，粒子权重
		s = 0; // 得分
		const double *angle = m_laserAngles + m_initialBeamsSkip;
		OrientedPoint lp = p; // 把激光雷达转换到世界坐标
		lp.x += cos(p.theta) * m_laserPose.x - sin(p.theta) * m_laserPose.y;
		lp.y += sin(p.theta) * m_laserPose.x + cos(p.theta) * m_laserPose.y;
		lp.theta += m_laserPose.theta;
		double noHit = nullLikelihood / (m_likelihoodSigma); // 激光点未击中 nullLikelihood=-0.5
		unsigned int skip = 0;
		unsigned int c = 0;
		double freeDelta = map.getDelta() * m_freeCellRatio;
		for (const double *r = readings + m_initialBeamsSkip; r < readings + m_laserBeams; r++, angle++)
		{
			skip++;
			skip = skip > m_likelihoodSkip ? 0 : skip; // 隔m_likelihoodSkip个激光束就跳过本次激光束处理
			if (*r > m_usableRange)
				continue;
			if (skip)
				continue;
			Point phit = lp;
			phit.x += *r * cos(lp.theta + *angle);
			phit.y += *r * sin(lp.theta + *angle);
			IntPoint iphit = map.world2map(phit);
			Point pfree = lp;
			pfree.x += (*r - freeDelta) * cos(lp.theta + *angle);
			pfree.y += (*r - freeDelta) * sin(lp.theta + *angle);
			pfree = pfree - phit;
			IntPoint ipfree = map.world2map(pfree);
			bool found = false;
			Point bestMu(0., 0.);
			for (int xx = -m_kernelSize; xx <= m_kernelSize; xx++)
				for (int yy = -m_kernelSize; yy <= m_kernelSize; yy++)
				{
					IntPoint pr = iphit + IntPoint(xx, yy);
					IntPoint pf = pr + ipfree;
					// AccessibilityState s=map.storage().cellState(pr);
					// if (s&Inside && s&Allocated){
					const PointAccumulator &cell = map.cell(pr);
					const PointAccumulator &fcell = map.cell(pf);
					if (((double)cell) > m_fullnessThreshold && ((double)fcell) < m_fullnessThreshold)
					{ // 找到合法的点
						Point mu = phit - cell.mean();
						if (!found)
						{
							bestMu = mu;
							found = true;
						}
						else
							bestMu = (mu * mu) < (bestMu * bestMu) ? mu : bestMu;
					}
					//}
				}
			if (found)
			{ // 计算得分
				s += exp(-1. / m_gaussianSigma * bestMu * bestMu);
				c++;
			}
			if (!skip)
			{ // 计算击中似然与未击中的似然总和
				double f = (-1. / m_likelihoodSigma) * (bestMu * bestMu);
				l += (found) ? f : noHit;
			}
		}
		return c;
	}

};

#endif
