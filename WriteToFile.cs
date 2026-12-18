using System.IO;
using UnityEngine;
using System.Collections.Generic;
using System.Linq;
using System.Globalization;

public class WriteToFile
{
    private StreamWriter writer;
    private bool isLogging = false;
    private List<string> headers = new List<string>();
    private bool headerWritten = false;


    // Call once to start logging
    public void StartLogging(string filePath)
    {
        // Ensure directory exists
        string directory = Path.GetDirectoryName(filePath);
        if (!Directory.Exists(directory))
            Directory.CreateDirectory(directory);

        writer = new StreamWriter(filePath);
        headerWritten = false;
        // Header
        // writer.WriteLine("Time,");

        isLogging = true;

        Debug.Log("Logging started: " + filePath);
    }

    // Call every iteration (Update / FixedUpdate)
    public void LogData(Dictionary<string, float> data, Dictionary<string, string> additionalData = null)
    {
        if (!isLogging || writer == null)
            return;

        // Write header only once
        if (!headerWritten)
        {
            headers = data.Keys.ToList();
            if (additionalData != null)
            {
                headers.AddRange(additionalData.Keys);
            }
            writer.WriteLine(string.Join(",", headers));
            writer.Flush();
            headerWritten = true;
        }

        // Ensure consistent column order
        List<string> row = new List<string>();

        foreach (var key in headers)
        {
            if (data.ContainsKey(key))
                row.Add(data[key].ToString("F4", CultureInfo.InvariantCulture));
            else if (additionalData != null && additionalData.ContainsKey(key))
                row.Add(EscapeCsv(additionalData[key]));
            else
                row.Add(""); // missing value
        }

        writer.WriteLine(string.Join(",", row));
    }

    public void LogOrderedData(IReadOnlyList<string> orderedHeaders, Dictionary<string, string> data)
    {
        if (!isLogging || writer == null || orderedHeaders == null || data == null)
        {
            return;
        }

        if (!headerWritten)
        {
            headers = new List<string>(orderedHeaders);
            writer.WriteLine(string.Join(",", headers));
            writer.Flush();
            headerWritten = true;
        }

        List<string> row = new List<string>(headers.Count);
        foreach (string header in headers)
        {
            if (data.ContainsKey(header))
            {
                row.Add(EscapeCsv(data[header]));
            }
            else
            {
                row.Add("");
            }
        }

        writer.WriteLine(string.Join(",", row));
    }

    private static string EscapeCsv(string value)
    {
        if (string.IsNullOrEmpty(value)) return "";

        if (value.Contains(",") || value.Contains("\"") || value.Contains("\n"))
        {
            return "\"" + value.Replace("\"", "\"\"") + "\"";
        }

        return value;
    }

    // Call once when done
    public void StopLogging()
    {
        if (writer != null)
        {
            writer.Flush();
            writer.Close();
            writer = null;
        }

        isLogging = false;

        //Debug.Log("Logging stopped.");*
    }
}
