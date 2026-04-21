//
// Created by rhine on 2023/6/13.
//

#ifndef TK_PREDICTION_B_SPLINE_H
#define TK_PREDICTION_B_SPLINE_H

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>
using namespace std;
using namespace Eigen;

double baseFunction(int i, int k, double u, vector<double> node_vector);

vector<double> u_quasi_uniform(int n, int k);

vector<double> u_piecewise_B_Spline(int n, int k);

#endif  // TK_PREDICTION_B_SPLINE_H
