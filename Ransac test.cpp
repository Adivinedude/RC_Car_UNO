#include <iostream>
#include <fstream> 
#include <cstdlib> // 1. Added for the system() function
#include "..\RC_Car_UNO\config.h"
#include "..\RC_Car_UNO\src\RANSAC.h"

#define OUTPUT_FILE_PATH R"(C:\Users\adivi\Documents\school\AUMF1150\RC_Car_UNO\ransac_output.csv)"
#define PLOT_SCRIPT_PATH R"(C:\Users\adivi\Documents\school\AUMF1150\RC_Car_UNO\plot_output.py)"
#define RUN_PLOT_COMMAND "python \"" PLOT_SCRIPT_PATH "\""

cMapData::COORD my_data[] =
{ {-500, 400}, {-450, 400}, {-400, 400}, {-350, 400}, {-300, 400},
  {-250, 400}, {-200, 400}, {-100, 400}, {-50,  425}, { -25, 450} ,
  { 0, 475  }, { 25,  500}, {  50, 525}, { 75,  550}, { 100, 575},
  {100, 525}, {100, 475}, {100, 425} };

int main()
{
    std::cout << "Test Data:\n";
    for (size_t i = 0; i < MAP_DATA_SIZE_POINT_LIST; i++)
    {
        cMapData::point_list[i].pos.x = my_data[i].x;
        cMapData::point_list[i].pos.y = my_data[i].y;
        cMapData::point_list[i].active = true;
    }
    std::cout << std::endl << "Data loaded. starting process loop." << std::endl;
    cRansac::Setup(RANSAC_MIN_DISTANCE);
    cRansac::startProcessing();
    uint32_t loop_counter = 0;
    for (; loop_counter < 10000 && cRansac::getState() != 0; loop_counter++)
    {
        cRansac::loop();
    }
    std::cout << std::endl << "Finished: " << loop_counter << std::endl;

    // Open the CSV file using your defined macro
    std::ofstream csv_file(OUTPUT_FILE_PATH);
    if (csv_file.is_open())
    {
        csv_file << "type,x1,y1,x2,y2\n";

        for (size_t i = 0; i < MAP_DATA_SIZE_POINT_LIST; i++)
        {
            csv_file << "point," << my_data[i].x << "," << my_data[i].y << ",,\n";
        }

        for (size_t i = 0; i < MAP_DATA_SIZE_OBJECT_LIST; i++)
        {
            if (cMapData::object_list[i].active)
            {
                csv_file << "segment,"
                    << cMapData::object_list[i].begin.x << ","
                    << cMapData::object_list[i].begin.y << ","
                    << cMapData::object_list[i].end.x << ","
                    << cMapData::object_list[i].end.y << "\n";
            }
        }
        csv_file.close();
        std::cout << "Successfully generated CSV file for plotting!" << std::endl;

        // 3. Launch the Python plotting script automatically
        std::cout << "Launching Python plotting script..." << std::endl;
        std::system(RUN_PLOT_COMMAND);
    }
    else
    {
        std::cerr << "Error: Could not open file path for writing." << std::endl;
    }

    std::cout << std::endl << "Points:" << std::endl;
    for (size_t i = 0; i < MAP_DATA_SIZE_POINT_LIST; i++)
    {
        if (cMapData::point_list[i].active)
        {
            RANSAC_PRINT_COORD(cMapData::point_list[i].pos);
            std::cout << " ";
        }
    }
    std::cout << std::endl << "Lines:" << std::endl;
    for (size_t i = 0; i < MAP_DATA_SIZE_OBJECT_LIST; i++)
    {
        if (cMapData::object_list[i].active)
        {
            RANSAC_PRINT_COORD(cMapData::object_list[i].begin);
            std::cout << ", ";
            RANSAC_PRINT_COORD(cMapData::object_list[i].end);
            std::cout << std::endl;
        }
    }
    system("pause");
    return 0;
}
