int main() {
    seedRandom(time(0));

    cout << "============================================================\n"
         << "   MAYDAY-404  |  Real-Time Console Aviation Simulator\n"
         << "   CL2001 Data Structures Semester Project\n"
         << "============================================================\n";

    GameEngine engine;
    engine.setDataDirectory(dataDir);
    engine.run();

    return 0;
}