#include "regex_functions.h"

#include <Regexp.h>

//char* regex_call_match = (char*)"^[A-Z]{1,2}|[0-9][A-Z])[0-9][A-Z]{1,3}(-[0-9]{1,2}|$";
char* regex_call_match = (char*)"^[0-9A-Z]?[A-Z]?[0-9]+[A-Z][A-Z]?[A-Z]?[%-]?[0-9]?[0-9]?$";

int ret_call;

bool isSpecialTargetCall(const char *callsign)
{
	return strcmp(callsign, "*") == 0 ||	// TOALL message
	       strcmp(callsign, "H") == 0 ||	// HEY Message
	       strcmp(callsign, "HG") == 0 ||	// HEY Message from Gateway
	       strcmp(callsign, "TEST") == 0 ||
	       strcmp(callsign, "TESTER") == 0;
}

bool checkRegexCall(String callsign)
{
	if(callsign.length() < 1)
		return false;

	// not legal
	// DE ... Germany SWL-Callsign
	if(callsign.compareTo("DE") == 0)
		return false;

	// legal
	if(isSpecialTargetCall(callsign.c_str()))
		return true;

	if(callsign.compareTo("BOT GATE") == 0)
		return true;

	if(callsign.compareTo("WLNK-1") == 0)
		return true;

	if(callsign.compareTo("APRS2SOTA") == 0)
		return true;

	if(callsign.compareTo("OE2YOTA-1") == 0)
		return true;

	// local: the loop, radio and BLE tasks all check callsigns
	MatchState regex_call;
	regex_call.Target((char*)callsign.c_str());

	if(regex_call.Match(regex_call_match) <= 0)
		return false;

	return true;
}

String callRejectHint(const String &callsign)
{
	if(callsign.indexOf('/') >= 0)
		return String(" (letters, digits and an optional -SSID; no '/' country prefix, use the home call and the SSID)");

	return String(" (letters, digits and an optional -SSID)");
}

bool checkViaList(const String &list)
{
	// node_via ist char[40]: lieber ablehnen als stillschweigend abschneiden
	if(list.length() < 1 || list.length() > 39)
		return false;

	unsigned int iStart = 0;

	while(true)
	{
		int iComma = -1;

		for(unsigned int ic = iStart; ic < list.length(); ic++)
		{
			if(list.charAt(ic) == ',')
			{
				iComma = ic;
				break;
			}
		}

		String sToken = (iComma < 0) ? list.substring(iStart) : list.substring(iStart, iComma);

		// leerer Eintrag (fuehrendes, abschliessendes oder doppeltes Komma)
		if(sToken.length() < 1)
			return false;

		// Sondermarken, die checkRegexCall() durchlaesst, sind keine Hops
		if(sToken.compareTo("*") == 0 || sToken.compareTo("H") == 0 || sToken.compareTo("HG") == 0)
			return false;

		if(!checkRegexCall(sToken))
			return false;

		// SSID muss 1-2 Ziffern haben (0..99); ein blankes "-" laesst die Regex durch
		int iDash = sToken.indexOf('-');
		if(iDash >= 0)
		{
			String sSSID = sToken.substring(iDash + 1);

			if(sSSID.length() < 1 || sSSID.length() > 2)
				return false;

			// "-05"/"-00": das eigene Rufzeichen eines Relais ist kanonisch "-5"
			// (normalizeOwnCall), checkMesh() vergleicht exakt -- traefe nie
			if(sSSID.length() == 2 && sSSID.charAt(0) == '0')
				return false;

			for(unsigned int ic = 0; ic < sSSID.length(); ic++)
			{
				char cc = sSSID.charAt(ic);

				if(cc < '0' || cc > '9')
					return false;
			}
		}

		if(iComma < 0)
			break;

		iStart = iComma + 1;
	}

	return true;
}

String viaCanonical(const String &value)
{
	String sVia = value;
	sVia.trim();
	sVia.toUpperCase();

	if(sVia.compareTo("NONE") == 0)
		sVia = "";

	return sVia;
}

bool normalizeOwnCall(String &callsign)
{
	int iDash = callsign.indexOf('-');

	// Ohne SSID bleibt das Rufzeichen, wie es ist. Das war schon immer
	// zulaessig, und die Weitergabe an APRS.fi haengt daran, ob eine SSID
	// gesetzt ist oder nicht.
	if(iDash < 0)
		return callsign.length() <= 9;

	String sBase = callsign.substring(0, iDash);
	String sSSID = callsign.substring(iDash + 1);

	// Nur gewoehnliche Rufzeichen anfassen. APRS verlangt eine Basis von
	// mindestens drei Zeichen, AX.25 laesst hoechstens sechs zu, und ein
	// Rufzeichen traegt immer mindestens eine Ziffer und einen Buchstaben.
	// Damit bleiben die Sondermarken, die checkRegexCall() durchlaesst --
	// "*", "H", "HG", "TEST", "TESTER", "WLNK-1", "APRS2SOTA", "OE2YOTA-1" --
	// von selbst unberuehrt, ohne sie hier noch einmal aufzuzaehlen.
	if(sBase.length() < 3 || sBase.length() > 6)
		return callsign.length() <= 9;

	bool bDigit = false;
	bool bAlpha = false;

	for(unsigned int ic = 0; ic < sBase.length(); ic++)
	{
		char cc = sBase.charAt(ic);

		if(cc >= '0' && cc <= '9')
			bDigit = true;
		else
		if(cc >= 'A' && cc <= 'Z')
			bAlpha = true;
		else
			return callsign.length() <= 9;
	}

	if(!bDigit || !bAlpha)
		return callsign.length() <= 9;

	// Die SSID ist eine Zahl, kein Text: "-01" und "-1" bezeichnen dieselbe
	// Station, kanonisch ist die Form ohne fuehrende Null. "-0", "-00" und
	// ein leerer Bindestrich sind in APRS dasselbe wie "keine SSID" ("no SSID
	// represents a zero SSID"), kanonisch ist dann das blanke Rufzeichen.
	for(unsigned int ic = 0; ic < sSSID.length(); ic++)
	{
		char cc = sSSID.charAt(ic);

		if(cc < '0' || cc > '9')
			return callsign.length() <= 9;
	}

	int iSSID = sSSID.toInt();

	String sOut = (iSSID == 0) ? sBase : sBase + "-" + String(iSSID);

	// APRS-IS begrenzt Rufzeichen samt SSID auf neun Zeichen, und genau so
	// gross ist meshcom_settings.node_call (neun Zeichen plus Nullbyte). Was
	// nicht hineinpasst, wird zurueckgewiesen statt stillschweigend
	// abgeschnitten.
	if(sOut.length() > 9)
		return false;

	callsign = sOut;

	return true;
}
