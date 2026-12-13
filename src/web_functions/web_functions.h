
#ifndef _WEB_FUNCTIONS_H_
#define _WEB_FUNCTIONS_H_


/**
 * defien some response types we are going to use
 */
#define RESPONSE_TYPE_TEXT 0
#define RESPONSE_TYPE_JSON 1

// WebServer
void startWebserver();
void loopWebserver();
void stopWebserver();



// Common functions
struct WebReq; // web_request.h
String decodeURLPercentCoding(const String &input);
void work_webpage(void);


// Pages
void deliver_scaffold(bool bget_password);        // delivers the scaffold to the browser. Includes the info-page as initial content OR a login page, if (bget_password) is TRUE.
void pwd_webpage();             // ToDo 


// dynamically loaded page contents
void sub_page_info();           // info page
void sub_page_position();       // position page
void sub_page_wx();             // WX page
void sub_page_setup();          // setup page
void sub_page_messages();
void webPositionCard();        // Position card (web_page_setup.cpp), shown on the position page
void webTempCard();            // Temperature swap/offset card (web_page_setup.cpp), shown on the WX page
void webAnalogCard();          // Analog input card and value table (web_page_setup.cpp), shown on the Pins page
void webGroupsCard();           // Groups / messaging card (web_page_setup.cpp), shown on the messages page       // messages page
void sub_page_rxlog();          // RX Log page
void sub_page_path();           // path page
void sub_page_mheard();         // mheard page
void sub_page_spectrum();       // spectrum scan page
#if defined(ENABLE_MSGSTORE)
void sub_page_mailbox();        // mailbox (store node) page, stage 3
#endif
void sub_page_unknown();        // a 404 - page
void sub_content_messages();    // only the formatted messages, not the complete message page
void sub_page_login();          // login page
void webLoginScaffoldJs();      // WEB-AUTH-01: login/logout JS (SHA-256, HMAC, nonce login), web_login_page.cpp

// related functions
void send_http_header(uint16_t http_status_code, uint8_t response_type, const char *extra_header = nullptr);        // create and send a HTML Header 
void _setup_check_caption(char *out, size_t outLen, const char *label);  // caption of a check-mark button: the icon with the accessible name "Save <label>" (BITV)
void _create_setup_textinput_element(const char id[], const char labelText[], String inputValue, const char placeHolder[], const char parameterName[], uint8_t maxlength, bool isPassword, bool needConfirm);  // create and send a textinput element used in setup
void _create_setup_switch_element(const char id[], const char labelText[], const char descriptionText[], bool checked, const char warnText[] = nullptr, bool warnVisible = false, bool disabled = false);     // create and send a switch element used in setup; TRK-01: optional Warnhinweis neben dem Switch; WEB-UI-02: disabled = greyed, not clickable
void _create_meshcom_subheader(String title);                                   // create the sub-page sub-header ( that header containing the date, time and title)
void _create_button_component(bool needConfirm, String confirmText, String onClickHandler, String buttonCaption);



// WEB REST API
void send_message(const WebReq &);                // send a message to the mesh
void call_function(const WebReq &, const String &full_header);      // call a node funtion (e.g. sendpos)
void setparam(const WebReq &, const String &full_header); // set a parameter: name/value from the parsed query, the header text for the X-MC guard
void getparam(const WebReq &);              // get a parameter: name from the parsed query

//ToDo: get messages as json


#endif