
#ifdef MACOSX
// This is to overcome a possible bug in Apple's GCC.
#define isnan(x) (x == FP_NAN)
#endif

/**Just scan match every single particle.
If the scan matching fails, the particle gets a default likelihood.*/
/*
(1)  函数调用optimize()计算激光、地图匹配结果，若得分超过阈值认为匹配成功更新位姿，若匹配失败则使用里程计更新位姿；
(2)  调用likelihoodAndScore()函数计算粒子的似然和表示权重并更新。
*/
inline void GridSlamProcessor::scanMatch(const double *plainReading)
{
  // sample a new pose from each scan in the reference

  double sumScore = 0;                                                                   // 总得分初始化
  for (ParticleVector::iterator it = m_particles.begin(); it != m_particles.end(); it++) // 对每个粒子都进行优化
  {
    OrientedPoint corrected;
    double score, l, s;
    score = m_matcher.optimize(corrected, it->map, it->pose, plainReading); // 计算每个粒子的得分，函数主要入口 优化
    //    it->pose=corrected;
    if (score > m_minimumScore) // 如果分值大于有效最小阈值,就进行更新位姿
    {
      it->pose = corrected;
    }
    else
    {
      if (m_infoStream)
      {
        m_infoStream << "Scan Matching Failed, using odometry. Likelihood=" << l << std::endl;
        m_infoStream << "lp:" << m_lastPartPose.x << " " << m_lastPartPose.y << " " << m_lastPartPose.theta << std::endl;
        m_infoStream << "op:" << m_odoPose.x << " " << m_odoPose.y << " " << m_odoPose.theta << std::endl;
      }
    }
    // 粒子的最优位姿计算了之后，重新计算粒子的权重，optimize得到了最优位姿，likelihoodAndScore算最优位姿的得分，分值为:l
    m_matcher.likelihoodAndScore(s, l, it->map, it->pose, plainReading); // 计算粒子似然权重和
    sumScore += score;
    it->weight += l;
    it->weightSum += l;

    // set up the selective copy of the active area
    // by detaching the areas that will be updated
    m_matcher.invalidateActiveArea();
    m_matcher.computeActiveArea(it->map, it->pose, plainReading); // 计算粒子扫描到的地图上的自由空间
  }
  if (m_infoStream)
    m_infoStream << "Average Scan Matching Score=" << sumScore / m_particles.size() << std::endl; // 打印平均分
}

inline void GridSlamProcessor::normalize()
{
  // normalize the log m_weights
  double gain = 1. / (m_obsSigmaGain * m_particles.size());
  double lmax = -std::numeric_limits<double>::max();
  for (ParticleVector::iterator it = m_particles.begin(); it != m_particles.end(); it++)
  {
    lmax = it->weight > lmax ? it->weight : lmax;
  }
  // cout << "!!!!!!!!!!! maxwaight= "<< lmax << endl;

  m_weights.clear();
  double wcum = 0;
  m_neff = 0;
  for (std::vector<Particle>::iterator it = m_particles.begin(); it != m_particles.end(); it++)
  {
    m_weights.push_back(exp(gain * (it->weight - lmax)));
    wcum += m_weights.back();
    // cout << "l=" << it->weight<< endl;
  }

  m_neff = 0;
  for (std::vector<double>::iterator it = m_weights.begin(); it != m_weights.end(); it++)
  {
    *it = *it / wcum;
    double w = *it;
    m_neff += w * w;
  }
  m_neff = 1. / m_neff;
}
/*
重采样函数是为了消除早期SIS粒子滤波器的粒子退化问题。 其基本思想是对赋予权重的粒子集合进行重新采样，从中取出权重较小的粒子，增加权重较大的粒子。
重采样操作之后，所有的粒子权重都会被设置为一样的。
虽然，这一操作成功地解决了粒子退化问题，但它带来了一种所谓的粒子匮乏地问题，随着迭代次数的增加，粒子的多样性在下降。
为了缓解重采样的粒子退化问题，GMapping采取了一种自适应的方式进行重采样。
它定义了一个指标Neff来评价粒子权重的相似度，只有在Neff小于一个给定的阈值的时候才进行重采样。其背后的思想是，粒子的权重差异越小， 得到的粒子则更接近于对目标分布的采样。
(1) 根据m_neff判断是否进行重采样；
(2) 对选取的粒子执行重采样；
(3) 更新粒子地图与轨迹。
*/
inline bool GridSlamProcessor::resample(const double *plainReading, int adaptSize, const RangeReading *reading)
{

  bool hasResampled = false; // 重采样完成标志

  TNodeVector oldGeneration;                            // 存储粒子状态的容器 Vector
  for (unsigned int i = 0; i < m_particles.size(); i++) // 粒子状态存储
  {
    oldGeneration.push_back(m_particles[i].node);
  }

  if (m_neff < m_resampleThreshold * m_particles.size()) // m_neff在updateTreeWeights中更新，衡量粒子权重的相似性 当小于阈值时，执行重采样
  {

    if (m_infoStream)
      m_infoStream << "*************RESAMPLE***************" << std::endl;

    uniform_resampler<double, double> resampler;
    m_indexes = resampler.resampleIndexes(m_weights, adaptSize); // 返回一个std::vector<unsigned int>类型的数组，记录了采样后的样本在原始粒子集合的索引。

    if (m_outputStream.is_open()) // 保存文件
    {
      m_outputStream << "RESAMPLE " << m_indexes.size() << " ";
      for (std::vector<unsigned int>::const_iterator it = m_indexes.begin(); it != m_indexes.end(); it++)
      {
        m_outputStream << *it << " ";
      }
      m_outputStream << std::endl;
    }

    onResampleUpdate(); // 空的 虚函数
    // BEGIN: BUILDING TREE
    ParticleVector temp; // 用于记录采样后的粒子集合
    unsigned int j = 0;
    std::vector<unsigned int> deletedParticles; // this is for deleteing the particles which have been resampled away.

    //		cerr << "Existing Nodes:" ;
    for (unsigned int i = 0; i < m_indexes.size(); i++) // 按照索引值遍历，记录不在索引中的粒子，之后再删除
    {
      //			cerr << " " << m_indexes[i];
      while (j < m_indexes[i])
      {
        deletedParticles.push_back(j);
        j++;
      }
      if (j == m_indexes[i])
        j++;
      Particle &p = m_particles[m_indexes[i]]; // 为各个粒子更新位姿与传感器数据
      TNode *node = 0;
      TNode *oldNode = oldGeneration[m_indexes[i]];
      //			cerr << i << "->" << m_indexes[i] << "B("<<oldNode->childs <<") ";
      node = new TNode(p.pose, 0, oldNode, 0);
      // node->reading=0;
      node->reading = reading;
      //			cerr << "A("<<node->parent->childs <<") " <<endl;

      temp.push_back(p); // 将选取的样本记录在集合temp中
      temp.back().node = node;
      temp.back().previousIndex = m_indexes[i];
    }
    while (j < m_indexes.size()) // 记录剩余粒子
    {
      deletedParticles.push_back(j);
      j++;
    }
    //		cerr << endl;
    std::cerr << "Deleting Nodes:";
    for (unsigned int i = 0; i < deletedParticles.size(); i++) // 释放内存
    {
      std::cerr << " " << deletedParticles[i];
      delete m_particles[deletedParticles[i]].node;
      m_particles[deletedParticles[i]].node = 0;
    }
    std::cerr << " Done" << std::endl;

    // END: BUILDING TREE
    std::cerr << "Deleting old particles...";
    m_particles.clear();
    std::cerr << "Done" << std::endl;
    std::cerr << "Copying Particles and  Registering  scans...";
    for (ParticleVector::iterator it = temp.begin(); it != temp.end(); it++) // 为重采样的粒子更新地图
    {
      it->setWeight(0);
      m_matcher.invalidateActiveArea();
      m_matcher.registerScan(it->map, it->pose, plainReading);
      m_particles.push_back(*it);
    }
    std::cerr << " Done" << std::endl;
    hasResampled = true;
  }
  else // 更新粒子轨迹和地图
  {
    int index = 0;
    std::cerr << "Registering Scans:";
    TNodeVector::iterator node_it = oldGeneration.begin();
    for (ParticleVector::iterator it = m_particles.begin(); it != m_particles.end(); it++)
    {
      // create a new node in the particle tree and add it to the old tree
      // BEGIN: BUILDING TREE
      TNode *node = 0;
      node = new TNode(it->pose, 0.0, *node_it, 0);

      // node->reading=0;
      node->reading = reading;
      it->node = node;

      // END: BUILDING TREE
      m_matcher.invalidateActiveArea();
      m_matcher.registerScan(it->map, it->pose, plainReading); // 计算占用栅格地图
      it->previousIndex = index;
      index++;
      node_it++;
    }
    std::cerr << "Done" << std::endl;
  }
  // END: BUILDING TREE

  return hasResampled;
}
