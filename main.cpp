#include "gurobi_c++.h"
#include <iostream>
#include <vector>
#include <string>
#include <fstream>
#include <iomanip>
#include <algorithm>

using namespace std;

struct Job {
    int id;
    string name;
    vector<int> processing_times;
};

// Funkcja do rysowania wykresu g,antta w konsoli
void printGanttChart(int n, int m, const vector<Job>& jobs,
                     const vector<vector<double>>& start_times,
                     const vector<vector<double>>& end_times,
                     const vector<int>& sequence) {
    cout << "\nUPROSZCZONY WYKRES GANTTA (Wizualizacja zajetosci maszyn):" << endl;
    for (int j = 0; j < m; j++) {
        cout << "Maszyna " << j << ": ";
        int current_pos = 0;
        for (int k : sequence) {
            // Rysuj przestoje (idle time )
            while (current_pos < start_times[k][j]) {
                cout << "-";
                current_pos++;
            }
            // Rysuj czas pracy zadania
            for (int t = 0; t < jobs[k].processing_times[j]; t++) {
                cout << (char)('A' + k);
                current_pos++;
            }
        }
        cout << " (Koniec: " << end_times[sequence.back()][j] << ")" << endl;
    }
}

int main() {
    try {
        ifstream dataFile("tai20x5.txt");
        if (!dataFile.is_open()) {
            cerr << "BLAD: Plik dane.txt nie istnieje w folderze wykonywalnym!" << endl;
            return 1;
        }

        int n, m;
        dataFile >> n >> m;
        vector<Job> jobs;
        for (int i = 0; i < n; i++) {
            Job j; j.id = i; j.name = "Zadanie_" + to_string(i);
            for (int k = 0; k < m; k++) {
                int t; dataFile >> t;
                j.processing_times.push_back(t);
            }
            jobs.push_back(j);
        }
        dataFile.close();

        // modelowanie
        GRBEnv env = GRBEnv(true);
        env.start();
        GRBModel model = GRBModel(env);
        model.set(GRB_StringAttr_ModelName, "FlowShop_Final");

        // model.set(GRB_IntParam_OutputFlag, 0);

        vector<vector<GRBVar>> x(n, vector<GRBVar>(n));
        for (int i = 0; i < n; i++)
            for (int k = 0; k < n; k++)
                x[i][k] = model.addVar(0.0, 1.0, 0.0, GRB_BINARY);

        vector<vector<GRBVar>> C(n, vector<GRBVar>(m));
        for (int k = 0; k < n; k++)
            for (int j = 0; j < m; j++)
                C[k][j] = model.addVar(0.0, GRB_INFINITY, 0.0, GRB_CONTINUOUS);

        GRBVar cmax = model.addVar(0.0, GRB_INFINITY, 1.0, GRB_CONTINUOUS, "Cmax");

        // ograniczenia
        for (int i = 0; i < n; i++) {
            GRBLinExpr row = 0;
            for (int k = 0; k < n; k++) row += x[i][k];
            model.addConstr(row == 1);
        }
        for (int k = 0; k < n; k++) {
            GRBLinExpr col = 0;
            for (int i = 0; i < n; i++) col += x[i][k];
            model.addConstr(col == 1);
        }

        for (int k = 0; k < n; k++) {
            for (int j = 0; j < m; j++) {
                GRBLinExpr p_kj = 0;
                for (int i = 0; i < n; i++) p_kj += x[i][k] * jobs[i].processing_times[j];

                if (j > 0) model.addConstr(C[k][j] >= C[k][j - 1] + p_kj);
                if (k > 0) model.addConstr(C[k][j] >= C[k - 1][j] + p_kj);
                if (k == 0 && j == 0) model.addConstr(C[k][j] >= p_kj);
            }
        }
        model.addConstr(cmax >= C[n - 1][m - 1]);

        // optymalizacja
        model.optimize();
        
        if (model.get(GRB_IntAttr_SolCount) > 0) {
            double final_cmax = model.get(GRB_DoubleAttr_ObjVal);
            double runtime = model.get(GRB_DoubleAttr_Runtime);

            cout << "\n" << string(50, '=') << endl;
            cout << "RAPORT KONCOWY ETAPU 1" << endl;
            cout << string(50, '=') << endl;
            cout << "Liczba zadan: " << n << " | Liczba maszyn: " << m << endl;
            cout << "Czas obliczen solvera: " << fixed << setprecision(4) << runtime << " s" << endl;
            cout << "Optymalne Cmax: " << (int)final_cmax << endl;
            cout << string(50, '-') << endl;

            vector<int> sequence;
            vector<vector<double>> start_times(n, vector<double>(m));
            vector<vector<double>> end_times(n, vector<double>(m));

            for (int k = 0; k < n; k++) {
                for (int i = 0; i < n; i++) {
                    if (x[i][k].get(GRB_DoubleAttr_X) > 0.5) {
                        sequence.push_back(i);
                        for (int j = 0; j < m; j++) {
                            end_times[i][j] = C[k][j].get(GRB_DoubleAttr_X);
                            start_times[i][j] = end_times[i][j] - jobs[i].processing_times[j];
                        }
                    }
                }
            }

            cout << left << setw(10) << "Kolejnosc" << setw(15) << "Nazwa" << "Harmonogram (Start-Koniec)" << endl;
            for (int idx = 0; idx < sequence.size(); idx++) {
                int job_id = sequence[idx];
                cout << left << setw(10) << idx + 1 << setw(15) << jobs[job_id].name;
                for (int j = 0; j < m; j++) {
                    cout << "M" << j << ":[" << (int)start_times[job_id][j] << "-" << (int)end_times[job_id][j] << "] ";
                }
                cout << endl;
            }

            printGanttChart(n, m, jobs, start_times, end_times, sequence);
            cout << string(50, '=') << endl;
        }

    } catch (GRBException e) {
        cout << "Blad Gurobi: " << e.getMessage() << endl;
    }
    return 0;
}