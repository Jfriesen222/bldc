# Link the XML, profile and protocol implementation from the desktop build.
# Use its qmake Makefile as the first -f and this file as the second.
WIZARD_OBJS = $(filter-out main.o %/main.o,$(OBJECTS))

.PHONY: wizard-client
wizard-client: $(WIZARD_OBJS)
	$(CXX) -c $(CXXFLAGS) $(INCPATH) -o "$(WIZARD_OUT)/readback.o" "$(WIZARD_SOURCE)/client.cpp"
	$(LINK) $(LFLAGS) -o "$(WIZARD_OUT)/client" "$(WIZARD_OUT)/readback.o" $(WIZARD_OBJS) $(OBJCOMP) $(LIBS)
