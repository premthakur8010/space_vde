#include "ScenarioLoader.h"
#include <tinyxml2.h>
#include <stdexcept>
#include <sstream>
#include <algorithm>
#include <iostream>

using namespace tinyxml2;

std::shared_ptr<Scenario> ScenarioLoader::loadFromFile(const std::string& filepath) {
    XMLDocument doc;
    XMLError error = doc.LoadFile(filepath.c_str());
    
    if (error != XML_SUCCESS) {
        std::stringstream ss;
        ss << "Failed to load XML file: " << filepath
           << " (Error code: " << static_cast<int>(error) << ")";
        throw std::runtime_error(ss.str());
    }
    
    XMLElement* rootElement = doc.RootElement();
    if (!rootElement) {
        throw std::runtime_error("XML file has no root element");
    }
    
    // Get scenario name
    const char* scenarioName = rootElement->Attribute("name");
    if (!scenarioName) {
        throw std::runtime_error("Scenario element missing 'name' attribute");
    }
    
    auto scenario = std::make_shared<Scenario>(scenarioName);
    
    // Parse Simulation section
    XMLElement* simElement = rootElement->FirstChildElement("Simulation");
    if (simElement) {
        scenario->config = parseSimulationConfig(simElement);
    }
    
    // Parse PlatformParameters section (optional)
    XMLElement* paramsElement = rootElement->FirstChildElement("PlatformParameters");
    if (paramsElement) {
        scenario->platformParams = parsePlatformParameters(paramsElement);
    }
    
    // Parse Events section
    XMLElement* eventsElement = rootElement->FirstChildElement("Events");
    if (eventsElement) {
        scenario->events = parseEvents(eventsElement);
        
        // Sort events by time
        std::sort(scenario->events.begin(), scenario->events.end(),
                  [](const ContactEvent& a, const ContactEvent& b) {
                      return a.time < b.time;
                  });
    }
    
    std::cout << "Loaded scenario: " << scenario->name << "\n";
    std::cout << "  Duration: " << scenario->config.duration << " s\n";
    std::cout << "  Timestep: " << scenario->config.timestep << " s\n";
    std::cout << "  Total events: " << scenario->events.size() << "\n";
    
    return scenario;
}

SimulationConfig ScenarioLoader::parseSimulationConfig(const XMLElement* simElement) {
    SimulationConfig config;
    
    // Parse duration
    const XMLElement* durationElement = simElement->FirstChildElement("duration");
    if (durationElement) {
        config.duration = durationElement->DoubleText();
    }
    
    // Parse timestep
    const XMLElement* timestepElement = simElement->FirstChildElement("timestep");
    if (timestepElement) {
        config.timestep = timestepElement->DoubleText();
    }

    // Bug #2: A zero or negative timestep causes division-by-zero in totalSteps
    // computation and hangs/crashes the simulation loop.  Clamp to a safe minimum.
    if (config.timestep <= 0.0) {
        std::cerr << "[WARNING] Scenario timestep is " << config.timestep
                  << " s — clamping to 0.001 s (1000 Hz) to prevent division-by-zero.\n";
        config.timestep = 0.001;
    }
    if (config.duration <= 0.0) {
        std::cerr << "[WARNING] Scenario duration is " << config.duration
                  << " s — clamping to 1.0 s.\n";
        config.duration = 1.0;
    }
    
    return config;
}

PlatformParameters ScenarioLoader::parsePlatformParameters(const XMLElement* paramsElement) {
    PlatformParameters params;
    
    // Parse mass
    const XMLElement* massElement = paramsElement->FirstChildElement("mass");
    if (massElement) {
        params.mass = massElement->DoubleText();
    }
    
    // Parse inertia matrix
    const XMLElement* inertiaElement = paramsElement->FirstChildElement("inertia");
    if (inertiaElement) {
        // Expected format: Ixx, Iyy, Izz (diagonal matrix for a platform)
        const XMLElement* ixxElement = inertiaElement->FirstChildElement("Ixx");
        const XMLElement* iyyElement = inertiaElement->FirstChildElement("Iyy");
        const XMLElement* izzElement = inertiaElement->FirstChildElement("Izz");
        
        if (ixxElement) params.inertia(0, 0) = ixxElement->DoubleText();
        if (iyyElement) params.inertia(1, 1) = iyyElement->DoubleText();
        if (izzElement) params.inertia(2, 2) = izzElement->DoubleText();
    }
    
    return params;
}

std::vector<ContactEvent> ScenarioLoader::parseEvents(const XMLElement* eventsElement) {
    std::vector<ContactEvent> events;
    
    for (const XMLElement* contactElement = eventsElement->FirstChildElement("Contact");
         contactElement != nullptr;
         contactElement = contactElement->NextSiblingElement("Contact")) {
        
        ContactEvent event = parseContactEvent(contactElement);
        events.push_back(event);
    }
    
    return events;
}

ContactEvent ScenarioLoader::parseContactEvent(const XMLElement* contactElement) {
    ContactEvent event;
    
    // Get contact time
    const char* timeAttr = contactElement->Attribute("time");
    if (!timeAttr) {
        throw std::runtime_error("Contact element missing 'time' attribute");
    }
    // Bug #1: std::stod throws std::invalid_argument / std::out_of_range on bad input;
    // wrap it to produce a clear diagnostic instead of a silent crash.
    try {
        event.time = std::stod(timeAttr);
    } catch (const std::exception& e) {
        throw std::runtime_error(std::string("Contact 'time' attribute is not a valid number: '") + timeAttr + "' — " + e.what());
    }
    
    // Parse force readings
    for (const XMLElement* forceElement = contactElement->FirstChildElement("Force");
         forceElement != nullptr;
         forceElement = forceElement->NextSiblingElement("Force")) {
        
        ForceReading reading;
        
        // Get sensor ID
        const char* sensorAttr = forceElement->Attribute("sensor");
        if (!sensorAttr) {
            throw std::runtime_error("Force element missing 'sensor' attribute");
        }
        // Bug #1: guard stoi against invalid / out-of-range sensor IDs
        try {
            reading.sensorID = std::stoi(sensorAttr);
        } catch (const std::exception& e) {
            throw std::runtime_error(std::string("Force 'sensor' attribute is not a valid integer: '") + sensorAttr + "' — " + e.what());
        }
        
        // Get force components
        const char* fxAttr = forceElement->Attribute("fx");
        const char* fyAttr = forceElement->Attribute("fy");
        const char* fzAttr = forceElement->Attribute("fz");

        // Bug #1: guard stod against malformed force values
        auto safeStod = [](const char* attr, const char* name, double fallback) -> double {
            if (!attr) return fallback;
            try { return std::stod(attr); }
            catch (const std::exception& e) {
                throw std::runtime_error(std::string("Force '") + name + "' attribute is not a valid number: '" + attr + "' — " + e.what());
            }
        };
        reading.fx = safeStod(fxAttr, "fx", 0.0);
        reading.fy = safeStod(fyAttr, "fy", 0.0);
        reading.fz = safeStod(fzAttr, "fz", 0.0);
        
        event.forces.push_back(reading);
    }
    
    return event;
}
